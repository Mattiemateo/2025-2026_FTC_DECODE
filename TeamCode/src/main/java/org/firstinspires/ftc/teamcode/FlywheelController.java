package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Flywheel speed control. Call setTargetRPM every loop: each call is one step of the control.
 *
 * Own control (default): the hub's velocity PIDF let the speed sag far during a burst of shots
 * (1850 -> 1200) and then overshot (-> 2100): its P was too weak to push back, so its I wound up
 * while the speed was low and drove the wheel too fast afterwards. Now:
 *   - more than BOOST_BELOW_FRACTION below target: full power, recover as fast as the motor can;
 *   - otherwise feed-forward (power for this speed) + P on the error + an integral that only
 *     builds up close to the target (no wind-up during a shot) and is limited to I_MAX_POWER.
 * USE_HUB_PIDF = true goes back to the old hub control (FLYWHEEL_P/I/D/F).
 *
 * The hub's velocity reading comes in steps of 20 ticks/s = 46 flywheel RPM (only 26 ticks per
 * flywheel turn): at 1850 it reads 1800 or 1846, never in between. So the control works on a
 * smoothed speed (SPEED_FILTER_SEC), and full power only kicks in well below the target, more
 * than one step. getCurrentRPM() is the smoothed speed.
 */
public class FlywheelController {
    // All RPM values in this class and in ShotTable are FLYWHEEL RPM, not motor RPM.
    // Encoder ticks per MOTOR revolution (last season's calibration, motor was direct to the flywheel).
    public static double MOTOR_TICKS_PER_REV = 52.0;
    // Flywheel revolutions per motor revolution. 2026-11-08: geared up 2:1 for more flywheel speed.
    public static double GEAR_RATIO = 2.0;
    // Manual shooting (auto-aim off): 1800 = the shot-table speed for about 1 m (100 cm).
    public static double DEFAULT_RPM = 1800.0;
    public static double MAX_RPM = 6000.0; // flywheel

    public static boolean USE_HUB_PIDF = false;
    // Hub velocity PIDF (only with USE_HUB_PIDF).
    public static double FLYWHEEL_P = 9.0;
    public static double FLYWHEEL_I = 0.5;
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 15.0;

    // Own control.
    // Power per flywheel RPM to hold a speed. 2026-12-21: the first try (0.37 at 1850, from the old
    // FLYWHEEL_F) was too low: the wheel crawled from 1750 to 1850. Now 0.48 at 1850. Shot Calibration
    // shows the measured value ("Hold power"): put that in here.
    public static double KF_PER_RPM = 2.6e-4;
    // Extra power per RPM too slow (0.1 power at 50 RPM).
    public static double KP_PER_RPM = 0.002;
    // Integral: power per RPM-second, only within INTEGRATE_WITHIN_FRACTION of the target. Fixes a
    // wrong KF_PER_RPM (or a lower battery) within about a second.
    public static double KI_PER_RPM_SEC = 0.004;
    public static double INTEGRATE_WITHIN_FRACTION = 0.05;
    public static double I_MAX_POWER = 0.4;
    // Further below the target than this (fraction, on the raw reading): full power. More than one
    // reading step (46 RPM = 2.5 % at 1850), else a reading of 1800 at a target of 1850 already
    // gave full power and the speed chattered just under the target.
    public static double BOOST_BELOW_FRACTION = 0.04;
    // Smoothing of the speed reading (time constant, seconds).
    public static double SPEED_FILTER_SEC = 0.1;

    // Clock (nanoseconds); the tests replace it.
    static java.util.function.LongSupplier clock = System::nanoTime;

    private final DcMotorEx motor;
    private double targetRPM;
    private DcMotor.RunMode mode;
    private double integral = 0; // power
    private double power = 0;
    private long lastNanos = -1;
    private double smoothedRpm = Double.NaN;

    public FlywheelController(DcMotorEx motor) {
        this.motor = motor;
        motor.setPower(0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
        setMode(USE_HUB_PIDF ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Set the speed and run one control step. Call it every loop, also when the target is unchanged. */
    public void setTargetRPM(double rpm) {
        double ticksPerRev = ticksPerFlywheelRev();
        if (!Double.isFinite(rpm) || !Double.isFinite(ticksPerRev) || ticksPerRev <= 0) {
            throw new IllegalArgumentException("Flywheel RPM and encoder calibration must be valid");
        }
        targetRPM = Math.max(0, Math.min(rpm, MAX_RPM));
        long now = clock.getAsLong();
        double dt = lastNanos < 0 ? 0 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;
        double raw = getRawRPM();
        smoothedRpm = Double.isNaN(smoothedRpm) ? raw : smooth(smoothedRpm, raw, dt);
        if (targetRPM == 0) {
            integral = 0;
            power = 0;
            motor.setPower(0); // Cut power so FLOAT can coast instead of braking to zero RPM.
            return;
        }
        if (USE_HUB_PIDF) {
            setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setVelocity(targetRPM * ticksPerRev / 60.0);
            return;
        }
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // the encoder still counts; we do the control
        double[] step = controlStep(targetRPM, raw, smoothedRpm, integral, dt);
        power = step[0];
        integral = step[1];
        motor.setPower(power);
    }

    /** Smoothed speed after one more reading. */
    static double smooth(double smoothed, double raw, double dt) {
        if (SPEED_FILTER_SEC <= 0) return raw;
        return smoothed + (raw - smoothed) * dt / (SPEED_FILTER_SEC + dt);
    }

    /**
     * One step of the own control: {power 0..1, new integral}. Pure, for the unit tests.
     * rawRpm decides on full power; P and I work on the smoothed speed.
     */
    static double[] controlStep(double targetRpm, double rawRpm, double rpm, double integral, double dt) {
        if (targetRpm - rawRpm > BOOST_BELOW_FRACTION * targetRpm) {
            return new double[] {1.0, integral}; // far too slow (a ball just went through): all in
        }
        double error = targetRpm - rpm;
        if (Math.abs(error) <= INTEGRATE_WITHIN_FRACTION * targetRpm) {
            integral = Math.max(-I_MAX_POWER, Math.min(I_MAX_POWER, integral + KI_PER_RPM_SEC * error * dt));
        }
        double p = KF_PER_RPM * targetRpm + KP_PER_RPM * error + integral;
        return new double[] {Math.max(0, Math.min(1, p)), integral};
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    /** Smoothed flywheel speed (updated by setTargetRPM); the raw reading before the first call. */
    public double getCurrentRPM() {
        return Double.isNaN(smoothedRpm) ? getRawRPM() : smoothedRpm;
    }

    /** The hub's reading, in steps of about 46 RPM. */
    public double getRawRPM() {
        return motor.getVelocity() * 60.0 / ticksPerFlywheelRev();
    }

    /** Motor power the own control is sending (0..1); 0 with the hub PIDF. */
    public double getPower() {
        return power;
    }

    /** Within tolerance (fraction) of a non-zero target. */
    public boolean atSpeed(double tolerance) {
        return targetRPM > 0 && Math.abs(getCurrentRPM() - targetRPM) <= tolerance * targetRPM;
    }

    private void setMode(DcMotor.RunMode m) {
        if (m != mode) {
            motor.setMode(m);
            mode = m;
        }
    }

    /** Motor encoder ticks per flywheel revolution, through the gearing. */
    static double ticksPerFlywheelRev() {
        return MOTOR_TICKS_PER_REV / GEAR_RATIO;
    }
}
