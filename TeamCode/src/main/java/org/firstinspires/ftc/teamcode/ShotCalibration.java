package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Builds the ShotTable by hand: aim the turret yourself, enter the distance you measured, adjust
 * the RPM until shots go in, and save the row. The camera is not needed.
 *
 * Distance = horizontal floor distance from the turret to the point right under the middle of the
 * goal's tag sticker (that is what the robot measures in a match), in inches. Shoot straight on
 * (looking along the field's long axis, like Auto 1 from C1): TeleOp softens angled shots itself
 * (TurretController.ANGLED_SHOT_SHORTEN), so a table measured at an angle would come out too soft.
 *
 * During INIT: Circle = RED, Cross = BLUE (only matters if you use auto-aim or the camera check).
 * L1 / R1: turn the turret | Triangle: auto-aim on/off (starts OFF)
 * D-pad up / down: RPM +/- RPM_STEP (flywheel starts OFF; hold to repeat)
 * D-pad left / right: distance -/+ DISTANCE_STEP_IN (hold to repeat)
 * Square: feed (shoot), only while the flywheel is up to speed | Circle: transfer reverse | R2 / L2: intake in / out
 * Cross: save this row (distance + measured RPM) | Options: take the distance from the camera
 * Left stick / right stick X: drive slowly into position
 */
@TeleOp(name = "BIOBUZZ Shot Calibration", group = "BIOBUZZ")
public class ShotCalibration extends LinearOpMode {
    public static double RPM_STEP = 50.0;
    public static double DISTANCE_STEP_IN = 2.0;
    public static double START_DISTANCE_IN = 58.0;
    public static double DRIVE_SCALE = 0.4;
    // Holding a D-pad button repeats its step: first repeat after REPEAT_DELAY_SEC, then every REPEAT_EVERY_SEC.
    public static double REPEAT_DELAY_SEC = 0.4;
    public static double REPEAT_EVERY_SEC = 0.1;
    // After this long at one target speed the flywheel should be within REACH_FRACTION of it.
    public static double SPIN_UP_SEC = 3.0;
    public static double REACH_FRACTION = 0.9;
    // Hold power is shown once the target has been unchanged this long and the wheel is at speed.
    public static double HOLD_SETTLE_SEC = 4.0;
    // Camera distance: smoothed like the RPM, and forgotten after CAMERA_LOST_SEC without tags.
    public static double CAMERA_SMOOTHING = 0.2;
    public static double CAMERA_LOST_SEC = 0.5;

    private final BiobuzzRobot robot = new BiobuzzRobot();

    @Override
    public void runOpMode() {
        robot.init(hardwareMap, telemetry);
        while (opModeInInit()) {
            BiobuzzRobot.selectAlliance(gamepad1);
            telemetry.addData("Alliance", "%s  (Circle = RED, Cross = BLUE)", TurretController.ALLIANCE);
            robot.turretInitCheck(gamepad1, telemetry);
            telemetry.addLine("Stand still while shooting.");
            telemetry.addLine("Measure distance: turret to the floor point under the tag sticker's middle.");
            telemetry.update();
            idle();
        }

        double rpm = 0; // flywheel off until D-pad up
        double distance = START_DISTANCE_IN;
        double measuredRpm = 0; // smoothed: the table must hold the speed the flywheel really ran at
        double averagePower = 0; // the power moves every loop; its average is what holds the speed
        boolean autoAim = false;
        boolean lastTriangle = false, lastCross = false, lastOptions = false;
        ShotMonitor monitor = new ShotMonitor();
        Repeat up = new Repeat(), down = new Repeat(), left = new Repeat(), right = new Repeat();
        List<String> saved = new ArrayList<>();
        double rpmChangedAt = 0;
        double cameraDistance = 0, lastCameraAt = -1;
        boolean cameraSeen = false;

        try {
            while (opModeIsActive()) {
                robot.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, DRIVE_SCALE);
                robot.intake.setPower(BiobuzzRobot.INTAKE_POWER * (gamepad1.right_trigger - gamepad1.left_trigger));

                double now = getRuntime();
                double before = rpm;
                if (up.fires(gamepad1.dpad_up, now)) rpm = Math.min(FlywheelController.MAX_RPM, rpm + RPM_STEP);
                if (down.fires(gamepad1.dpad_down, now)) rpm = Math.max(0, rpm - RPM_STEP);
                if (rpm != before) rpmChangedAt = now;
                if (right.fires(gamepad1.dpad_right, now)) distance += DISTANCE_STEP_IN;
                if (left.fires(gamepad1.dpad_left, now)) distance = Math.max(0, distance - DISTANCE_STEP_IN);
                if (gamepad1.triangle && !lastTriangle) autoAim = !autoAim;
                // Read the camera directly: auto-aim's own distance only updates while auto-aim is on.
                double[] camera = robot.turret.cameraGoalNow();
                if (camera != null) {
                    cameraDistance = cameraSeen ? cameraDistance + CAMERA_SMOOTHING * (camera[0] - cameraDistance) : camera[0];
                    cameraSeen = true;
                    lastCameraAt = now;
                } else if (now - lastCameraAt > CAMERA_LOST_SEC) {
                    cameraSeen = false;
                }
                if (gamepad1.options && !lastOptions && cameraSeen) distance = Math.round(cameraDistance);

                lastTriangle = gamepad1.triangle;
                lastOptions = gamepad1.options;

                robot.turret.setRobotVelocity(0, 0); // standing still: no lead while calibrating
                robot.turret.enableAutoAim(autoAim);
                if (!autoAim) robot.turret.jogManual(BIOBUZZ.buttonAxis(gamepad1.right_bumper, gamepad1.left_bumper));
                robot.turret.update();

                robot.flywheel.setTargetRPM(rpm);
                // Feed only at speed, like auto-aim shooting in a match: every ball leaves at the same speed.
                boolean atSpeed = robot.flywheel.atSpeed(BIOBUZZ.RPM_TOLERANCE);
                double feed = BIOBUZZ.buttonAxis(gamepad1.square, gamepad1.circle);
                if (feed > 0 && !atSpeed) feed = 0;
                robot.transfer.setPower(BiobuzzRobot.TRANSFER_POWER * feed);
                monitor.update(rpm, robot.flywheel.getCurrentRPM(), robot.flywheel.getPower(), now);
                measuredRpm += 0.1 * (robot.flywheel.getCurrentRPM() - measuredRpm);
                averagePower += 0.02 * (robot.flywheel.getPower() - averagePower);

                String row = tableRow(distance, measuredRpm, ShotTable.flightTime(distance))
                        + (cameraSeen ? String.format(Locale.US, " // camera %.1f", cameraDistance) : " // camera not seen");
                if (gamepad1.cross && !lastCross) {
                    saved.add(row);
                    RobotLog.i("ShotCalibration row: " + row);
                }
                lastCross = gamepad1.cross;

                telemetry.addData("Distance (your tape)", "%.0f in   (D-pad left/right)", distance);
                telemetry.addData("Camera distance", cameraSeen
                        ? String.format(Locale.US, "%.1f in, goal %.0f in high, %d tags  (Options: use it)",
                            cameraDistance, camera != null ? camera[1] : Double.NaN, camera != null ? (int) camera[2] : 0)
                        : "not seen (fine - use the tape)");
                telemetry.addData("RPM target / measured avg", "%.0f / %.0f   (D-pad up/down, hold to repeat)%s",
                        rpm, measuredRpm, rpm == 0 ? "  - flywheel OFF" : "");
                if (gamepad1.square && !atSpeed) telemetry.addLine("Feed: waiting for the flywheel to get back up to speed");
                telemetry.addData("Last shot", monitor.summary());
                // Steady at speed for a while: the power now is what it takes to hold this speed.
                if (atSpeed && now - rpmChangedAt > HOLD_SETTLE_SEC && !gamepad1.square) {
                    double hold = averagePower;
                    telemetry.addData("Hold power (average)", "%.0f %% at %.0f RPM -> KF_PER_RPM = %.2e (now %.2e)",
                            100 * hold, rpm, hold / rpm, FlywheelController.KF_PER_RPM);
                }
                String flywheelProblem = flywheelProblem(rpm, measuredRpm, now - rpmChangedAt);
                if (flywheelProblem != null) telemetry.addLine("!! " + flywheelProblem);
                telemetry.addData("Battery", "%.1f V", robot.batteryVoltage());
                telemetry.addData("Turret", "%s, %.0f°", autoAim ? "auto-aim" : "manual (L1/R1)",
                        robot.turret.getCurrentAngle());
                telemetry.addData("Row now", row + "   (Cross: save)");
                telemetry.addLine("Saved rows - paste into ShotTable.ROWS (sorted by distance):");
                for (String s : saved) telemetry.addLine("    " + s);
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }

    /**
     * What each shot does to the flywheel: how far the speed drops, how long it takes to get back
     * within tolerance, the motor power meanwhile, and how far it overshoots afterwards. Power near
     * 100 % during recovery means the motor is the limit (hardware); well below means the control can
     * push harder (FlywheelController.KP_PER_RPM / BOOST_BELOW_FRACTION).
     */
    static final class ShotMonitor {
        public static double OVERSHOOT_WATCH_SEC = 1.0;
        private boolean inDip = false;
        private double dipStart, minRpm, powerSum;
        private int powerSamples;
        private double recoveredAt = Double.NaN, peakRpm;
        private String last = "no shot yet";

        void update(double targetRpm, double rpm, double power, double now) {
            if (targetRpm <= 0) {
                inDip = false;
                return;
            }
            double tolerance = BIOBUZZ.RPM_TOLERANCE * targetRpm;
            if (!inDip && rpm < targetRpm - tolerance && !Double.isNaN(recoveredAt)) {
                inDip = true; // was up to speed, now pulled down: a ball went through
                dipStart = now;
                minRpm = rpm;
                powerSum = 0;
                powerSamples = 0;
            }
            if (inDip) {
                minRpm = Math.min(minRpm, rpm);
                powerSum += power;
                powerSamples++;
                if (rpm >= targetRpm - tolerance) {
                    inDip = false;
                    recoveredAt = now;
                    peakRpm = rpm;
                    last = format(targetRpm, now);
                }
            } else if (Double.isNaN(recoveredAt) && Math.abs(rpm - targetRpm) <= tolerance) {
                recoveredAt = now; // first time at speed: from now on a drop counts as a shot
                peakRpm = rpm;
            } else if (!Double.isNaN(recoveredAt) && now - recoveredAt < OVERSHOOT_WATCH_SEC && rpm > peakRpm) {
                peakRpm = rpm;
                last = format(targetRpm, now);
            }
        }

        private String format(double targetRpm, double now) {
            return String.format(Locale.US, "dropped to %.0f (-%.0f %%), back in %.2f s at %.0f %% power, peak %.0f",
                minRpm, 100 * (targetRpm - minRpm) / targetRpm, recoveredAt - dipStart,
                100 * (powerSamples > 0 ? powerSum / powerSamples : 0), peakRpm);
        }

        String summary() {
            return inDip ? String.format(Locale.US, "recovering, %.0f so far", minRpm) : last;
        }
    }

    /** Press = one step; hold = repeat after REPEAT_DELAY_SEC, then every REPEAT_EVERY_SEC. */
    static final class Repeat {
        private boolean wasDown = false;
        private double nextAt = 0;

        boolean fires(boolean down, double now) {
            boolean fire = false;
            if (down && !wasDown) {
                fire = true;
                nextAt = now + REPEAT_DELAY_SEC;
            } else if (down && now >= nextAt) {
                fire = true;
                nextAt = now + REPEAT_EVERY_SEC;
            }
            wasDown = down;
            return fire;
        }
    }

    /**
     * A warning when the flywheel isn't doing what it is told, or null. Catches a new shooter that
     * spins the wrong way, or gearing that no longer matches FlywheelController.GEAR_RATIO.
     */
    static String flywheelProblem(double targetRpm, double measuredRpm, double secondsAtTarget) {
        if (targetRpm <= 0) return null;
        if (measuredRpm < -100) {
            return "Flywheel spins BACKWARDS: flip its direction in BiobuzzRobot (flywheelMotor.setDirection).";
        }
        if (secondsAtTarget > SPIN_UP_SEC && measuredRpm < REACH_FRACTION * targetRpm) {
            return String.format(Locale.US, "Flywheel stuck at %.0f of %.0f RPM: check FlywheelController.GEAR_RATIO "
                + "and KF_PER_RPM for the new shooter, and the battery.", measuredRpm, targetRpm);
        }
        return null;
    }

    /** One ShotTable.ROWS line: {distance, measured RPM, flight time}. Flight time: measure on video. */
    static String tableRow(double distanceIn, double rpm, double flightTimeSec) {
        return String.format(Locale.US, "{%.1f, %.0f, %.2f},", distanceIn, rpm, flightTimeSec);
    }
}
