package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.lang.reflect.Proxy;
import org.junit.Test;
import static org.junit.Assert.*;

public class FlywheelControllerTest {
    private static class MotorState {
        double power = 1;
        double velocity;
        DcMotor.RunMode mode;
        DcMotor.ZeroPowerBehavior zeroPowerBehavior;
        PIDFCoefficients pidf;
        boolean directionChanged;

        DcMotorEx motor() {
            return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                    new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "setPower": power = (double) args[0]; break;
                            case "setVelocity": velocity = (double) args[0]; break;
                            case "getVelocity": return velocity;
                            case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                            case "setZeroPowerBehavior": zeroPowerBehavior = (DcMotor.ZeroPowerBehavior) args[0]; break;
                            case "setPIDFCoefficients": pidf = (PIDFCoefficients) args[1]; break;
                            case "setDirection": directionChanged = true; break;
                        }
                        return null;
                    });
        }
    }

    @Test
    public void hubPidfModeControlsEncoderVelocityWithLastSeasonsCalibrationAndCoastsWhenOff() {
        FlywheelController.USE_HUB_PIDF = true;
        try {
            hubPidfMode();
        } finally {
            FlywheelController.USE_HUB_PIDF = false;
        }
    }

    private void hubPidfMode() {
        MotorState state = new MotorState();
        FlywheelController controller = new FlywheelController(state.motor());
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, state.mode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, state.zeroPowerBehavior);
        assertFalse(state.directionChanged);
        assertEquals(9, state.pidf.p, 0);
        assertEquals(0.5, state.pidf.i, 0);
        assertEquals(15, state.pidf.f, 0);
        // 2:1 gearing: 3000 flywheel RPM = 1500 motor RPM = 1500 / 60 * 52 = 1300 ticks/s.
        controller.setTargetRPM(3000);
        assertEquals(1300, state.velocity, 1e-9);
        assertEquals(3000, controller.getTargetRPM(), 1e-9);
        state.velocity = 1235;
        assertEquals(2850, controller.getRawRPM(), 1e-9);
        state.power = 0.8;
        controller.setTargetRPM(0);
        assertEquals(0, state.power, 0);
        assertEquals(0, controller.getTargetRPM(), 0);
        assertEquals(1235, state.velocity, 0); // Off cuts power instead of commanding a braking velocity.
    }

    private static long fakeNanos;

    @org.junit.Before
    public void fakeClock() {
        fakeNanos = 0;
        FlywheelController.clock = () -> fakeNanos;
    }

    @org.junit.After
    public void realClock() {
        FlywheelController.clock = System::nanoTime;
    }

    @Test
    public void ownControlRunsOnPowerAndCoastsWhenOff() {
        MotorState state = new MotorState();
        FlywheelController controller = new FlywheelController(state.motor());
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, state.mode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, state.zeroPowerBehavior);
        state.velocity = 0;
        controller.setTargetRPM(1850);
        assertEquals(1.0, state.power, 0); // standing still: full power to spin up
        // At speed (1850 RPM = 925 motor RPM = 801.7 ticks/s) for a second: the feed-forward.
        state.velocity = 1850 / 60.0 * FlywheelController.ticksPerFlywheelRev();
        for (int i = 0; i < 50; i++) {
            fakeNanos += 20_000_000L;
            controller.setTargetRPM(1850);
        }
        assertEquals(1850, controller.getCurrentRPM(), 1);
        assertEquals(FlywheelController.KF_PER_RPM * 1850, state.power, 0.06); // + a little integral from the approach
        assertTrue(controller.atSpeed(0.03));
        controller.setTargetRPM(0);
        assertEquals(0, state.power, 0);
        assertEquals(0, controller.getTargetRPM(), 0);
    }

    @Test
    public void ownControlRecoversAtFullPowerAndDoesNotWindUpDuringAShot() {
        double target = 1850;
        // A ball pulls the speed down to 1200: full power, integral untouched.
        double[] s = FlywheelController.controlStep(target, 1200, 1200, 0.05, 0.02);
        assertEquals(1.0, s[0], 0);
        assertEquals(0.05, s[1], 0);
        // A long dip doesn't build up the integral (that caused the 2100 RPM overshoot).
        double integral = 0;
        for (int i = 0; i < 100; i++) integral = FlywheelController.controlStep(target, 1300, 1300, integral, 0.02)[1];
        assertEquals(0, integral, 0);
        // Back near the target: less than full power, and above target it backs off.
        double near = FlywheelController.controlStep(target, 1830, 1830, 0, 0.02)[0];
        double over = FlywheelController.controlStep(target, 1950, 1950, 0, 0.02)[0];
        assertTrue(near < 1.0);
        assertTrue(over < near);
        // Just below the target (1.1 %): no boost, the integral fixes the steady error, and is limited.
        assertTrue(FlywheelController.controlStep(target, 1830, 1830, 0, 0.02)[0] < 1.0);
        integral = 0;
        for (int i = 0; i < 100000; i++) integral = FlywheelController.controlStep(target, 1830, 1830, integral, 0.02)[1];
        assertEquals(FlywheelController.I_MAX_POWER, integral, 1e-9);
    }

    @Test
    public void coarseSpeedReadingsDoNotTriggerFullPowerJustBelowTheTarget() {
        // The hub reads in steps of 20 ticks/s = 46 RPM: at 1850 the reading flips between 1800 and
        // 1846. A reading of 1800 used to give full power, so the speed chattered around 1815.
        MotorState state = new MotorState();
        FlywheelController controller = new FlywheelController(state.motor());
        double step = 20 * 60.0 / FlywheelController.ticksPerFlywheelRev();
        assertEquals(46.15, step, 0.01);
        double maxPower = 0;
        for (int i = 0; i < 200; i++) {
            state.velocity = (i % 2 == 0 ? 39 : 40) * 20; // 1800 / 1846 RPM
            fakeNanos += 20_000_000L;
            controller.setTargetRPM(1850);
            if (i > 10) maxPower = Math.max(maxPower, state.power);
        }
        assertTrue("never full power, was " + maxPower, maxPower < 1.0);
        assertEquals(1823, controller.getCurrentRPM(), 10); // smoothed: between the two steps
        // A real dip (a ball: reading 1754 = 4 steps below 1846) still gets full power.
        state.velocity = 38 * 20;
        fakeNanos += 20_000_000L;
        controller.setTargetRPM(1850);
        assertEquals(1.0, state.power, 0);
    }

    @Test
    public void clampsSpeedAndRejectsInvalidTargetsBeforeSendingMotorCommands() {
        FlywheelController.USE_HUB_PIDF = true;
        try {
            clampsAndRejects();
        } finally {
            FlywheelController.USE_HUB_PIDF = false;
        }
    }

    private void clampsAndRejects() {
        MotorState state = new MotorState();
        FlywheelController controller = new FlywheelController(state.motor());
        controller.setTargetRPM(9000);
        assertEquals(6000, controller.getTargetRPM(), 0);
        assertEquals(2600, state.velocity, 0);
        controller.setTargetRPM(-100);
        assertEquals(0, controller.getTargetRPM(), 0);
        assertThrows(IllegalArgumentException.class, () -> controller.setTargetRPM(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> controller.setTargetRPM(Double.POSITIVE_INFINITY));
    }
}
