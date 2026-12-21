package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * BIOBUZZ TeleOp (gamepad 1).
 *
 * During INIT: Circle = RED alliance, Cross = BLUE alliance
 * Left stick: drive/strafe | Right stick X: turn | Triggers: intake in/out
 * Left/Right bumper: turn turret | Triangle: toggle auto-aim
 * Square: auto-aim ON = hold to shoot (feeds only when aimed and up to speed);
 *         auto-aim OFF = hold for flywheel at DEFAULT_RPM
 * Cross/Circle: transfer forward/reverse (manual, e.g. to clear a jam)
 * D-pad up/down: FAR / AUDIENCE cell is tipped up (odometry aim only)
 * D-pad left/right: shot speed trim -/+ ShotTable.RPM_TRIM_STEP (all shots, auto and manual)
 * Options: robot is back at its start spot, re-zero odometry there
 * Rumble: a short buzz when the shot turns READY (auto-aim ON, Square not held)
 * Share (tap): odometry off/on (line hold, goal memory, shot lead) - e.g. a pod got knocked loose
 * Share (hold 0.6 s): driving assists off/on (stick shaping, heading hold, line hold)
 * L3: field-relative driving on/off | R3: "away from the drivers" = robot's current heading
 */
@TeleOp(name = "BIOBUZZ", group = "BIOBUZZ")
public class BIOBUZZ extends LinearOpMode {
    public static double DRIVE_SCALE = 0.8;
    // Auto-fire gate: every check must pass for the transfer to feed.
    public static double AIM_TOLERANCE_DEG = 2.0;
    public static double RPM_TOLERANCE = 0.03; // fraction of the target RPM
    public static double MAX_TARGET_AGE_SEC = 0.2;
    // Rumble when the shot turns READY, so the driver feels when to press Square (0 = off).
    public static int READY_RUMBLE_MS = 200;
    // READY must have been off this long before it buzzes again, so a flickering RPM check doesn't spam.
    public static double READY_REARM_SEC = 0.5;

    public static double SHARE_HOLD_SEC = 0.6;

    private final BiobuzzRobot robot = new BiobuzzRobot();
    private final DriveAssist assist = new DriveAssist();
    private final ElapsedTime sinceReady = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot.init(hardwareMap, telemetry);

        while (opModeInInit()) {
            BiobuzzRobot.selectAlliance(gamepad1);
            telemetry.addData("Alliance", "%s  (Circle = RED, Cross = BLUE)", TurretController.ALLIANCE);
            robot.turretInitCheck(gamepad1, telemetry);
            if (TurretController.AIM_SOURCE == TurretController.AimSource.ODOMETRY) {
                telemetry.addLine("Start: back against our alliance wall, centred, facing the HIVE.");
            }
            if (robot.localizer == null) telemetry.addData("Odometry OFF", robot.odometryError);
            if (BiobuzzAuto.hasHandoff()) {
                telemetry.addLine("Odometry: continuing from where autonomous ended (Options re-zeros at the start spot).");
            }
            telemetry.addLine("Bumpers: turret | Triangle: auto-aim | Square: shoot / flywheel");
            telemetry.update();
            idle();
        }

        boolean autoAim = false;
        boolean lastTriangle = false;
        double spinRpm = FlywheelController.DEFAULT_RPM;
        FieldAim.Cell cell = FieldAim.Cell.FAR;
        if (!restoreAutoPose()) {
            resetPoseToStart();
            assist.setFieldReference(robot.turret.imuHeadingDeg()); // robot starts facing away from the drivers
        }
        boolean lastL3 = false, lastR3 = false, shareConsumed = false;
        ElapsedTime shareHeld = new ElapsedTime();
        boolean lastShare = false;
        boolean lastDpadLeft = false, lastDpadRight = false;

        try {
            while (opModeIsActive()) {
                // Share: tap = odometry off/on, hold = driving assists off/on.
                if (gamepad1.share && !lastShare) {
                    shareHeld.reset();
                    shareConsumed = false;
                }
                if (gamepad1.share && !shareConsumed && shareHeld.seconds() >= SHARE_HOLD_SEC) {
                    assist.assistsOn = !assist.assistsOn;
                    shareConsumed = true;
                }
                if (!gamepad1.share && lastShare && !shareConsumed) {
                    robot.odometryEnabled = !robot.odometryEnabled;
                    robot.turret.forgetGoal();
                }
                lastShare = gamepad1.share;
                if (gamepad1.left_stick_button && !lastL3) assist.fieldRelative = !assist.fieldRelative;
                if (gamepad1.right_stick_button && !lastR3) assist.setFieldReference(robot.turret.imuHeadingDeg());
                lastL3 = gamepad1.left_stick_button;
                lastR3 = gamepad1.right_stick_button;

                Pose pose = robot.updateOdometry();
                double[] cmd = assist.update(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        robot.turret.imuHeadingDeg(), robot.turret.imuYawRateDegPerSec(),
                        pose != null, pose == null ? 0 : pose.x(), pose == null ? 0 : pose.y(),
                        pose == null ? 0 : Math.toDegrees(pose.heading()),
                        robot.velocityForward(), robot.velocityLeft());
                robot.drive(cmd[0], cmd[1], cmd[2], DRIVE_SCALE);
                telemetry.addData("Drive", "%s | odometry %s", assist.status(),
                        robot.odometryEnabled ? "ON" : "OFF (Share)");
                telemetry.addData("Sticks (fwd / right / turn)", "%.2f / %.2f / %.2f",
                        -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                robot.intake.setPower(BiobuzzRobot.INTAKE_POWER * (gamepad1.right_trigger - gamepad1.left_trigger));

                if (gamepad1.dpad_up) cell = FieldAim.Cell.FAR;
                if (gamepad1.dpad_down) cell = FieldAim.Cell.AUDIENCE;
                if (gamepad1.options) resetPoseToStart();
                if (gamepad1.dpad_left && !lastDpadLeft) ShotTable.RPM_TRIM -= ShotTable.RPM_TRIM_STEP;
                if (gamepad1.dpad_right && !lastDpadRight) ShotTable.RPM_TRIM += ShotTable.RPM_TRIM_STEP;
                lastDpadLeft = gamepad1.dpad_left;
                lastDpadRight = gamepad1.dpad_right;
                updateFieldAim(pose, cell);

                if (gamepad1.triangle && !lastTriangle) autoAim = !autoAim;
                lastTriangle = gamepad1.triangle;
                robot.turret.enableAutoAim(autoAim);
                if (!autoAim) {
                    robot.turret.jogManual(buttonAxis(gamepad1.right_bumper, gamepad1.left_bumper));
                }
                robot.turret.update();

                double manualTransfer = BiobuzzRobot.TRANSFER_POWER * buttonAxis(gamepad1.cross, gamepad1.circle);
                if (autoAim) {
                    // Keep the flywheel at the speed for the current shot distance, so a drive-by
                    // can fire straight away. Hold the last speed while the goal is briefly lost.
                    double distance = robot.turret.getShotDistanceIn();
                    if (distance > 0) spinRpm = ShotTable.rpm(robot.turret.getRpmDistanceIn());
                    robot.flywheel.setTargetRPM(spinRpm);
                    telemetry.addData("Shot distance / for RPM", "%.0f / %.0f in  (%.0f° off straight-on)",
                            distance, robot.turret.getRpmDistanceIn(), robot.turret.getShotOffAxisDeg());

                    String blocker = shotBlocker(robot.turret.isTargetInBlindSpot(), robot.turret.getAimErrorDeg(),
                            robot.flywheel.getCurrentRPM(), spinRpm, robot.turret.goalAgeForShot(), distance);
                    boolean fire = gamepad1.square && blocker == null;
                    robot.transfer.setPower(gamepad1.square ? (fire ? BiobuzzRobot.TRANSFER_POWER : 0) : manualTransfer);
                    telemetry.addData("Shot", blocker == null ? "READY" : "WAIT: " + blocker);
                    if (blocker == null) {
                        if (readyRumble(gamepad1.square, sinceReady.seconds())) gamepad1.rumble(READY_RUMBLE_MS);
                        sinceReady.reset();
                    }
                } else {
                    robot.flywheel.setTargetRPM(gamepad1.square ? manualRpm() : 0);
                    // With the flywheel on, feeding (Cross) waits until it is back up to speed after a
                    // shot, so every ball leaves at the same speed. Reverse (Circle) always works.
                    boolean waitForFlywheel = gamepad1.square && manualTransfer > 0
                            && !robot.flywheel.atSpeed(RPM_TOLERANCE);
                    robot.transfer.setPower(waitForFlywheel ? 0 : manualTransfer);
                }

                telemetry.addData("Auto-aim", autoAim ? "ON" : "OFF");
                telemetry.addData("Flywheel RPM (target/measured)", "%.0f / %.0f  (power %.0f %%)",
                        robot.flywheel.getTargetRPM(), robot.flywheel.getCurrentRPM(), 100 * robot.flywheel.getPower());
                telemetry.addData("Shot speed trim", "%+.0f RPM   (D-pad left/right)", ShotTable.RPM_TRIM);
                telemetry.addData("Battery", "%.1f V", robot.batteryVoltage());
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }

    /**
     * Why the robot may not shoot right now, or null when every check passes. rpm is the measured
     * flywheel speed: with a low battery it can lag the target, and only the real speed counts.
     */
    static String shotBlocker(boolean blindSpot, double aimErrorDeg, double rpm, double targetRpm,
                              double targetAgeSec, double distanceIn) {
        if (blindSpot) return "goal behind the turret's blind spot";
        if (targetAgeSec > MAX_TARGET_AGE_SEC) return "goal not seen";
        if (!ShotTable.inRange(distanceIn)) return String.format("distance %.0f in outside shot table", distanceIn);
        if (aimErrorDeg > AIM_TOLERANCE_DEG) return String.format("aiming (%.1f°)", aimErrorDeg);
        if (targetRpm <= 0 || Math.abs(rpm - targetRpm) > RPM_TOLERANCE * targetRpm) {
            return String.format("rpm %.0f/%.0f", rpm, targetRpm);
        }
        return null;
    }

    /**
     * Whether the shot turning READY should buzz the gamepad: only after READY was off for
     * READY_REARM_SEC, and not while Square is held (the robot is already shooting by itself).
     */
    static boolean readyRumble(boolean shooting, double secondsSinceReady) {
        return READY_RUMBLE_MS > 0 && !shooting && secondsSinceReady >= READY_REARM_SEC;
    }

    private boolean hasAlliance() {
        return TurretController.ALLIANCE != TurretController.Alliance.ANY;
    }

    private void resetPoseToStart() {
        if (robot.localizer == null || !hasAlliance()) return;
        double[] start = FieldAim.startPose(TurretController.ALLIANCE);
        try {
            robot.localizer.setPose(new Pose(start[0], start[1], Math.toRadians(start[2])));
            robot.turret.forgetGoal(); // remembered goal was in the old odometry coordinates
        } catch (RuntimeException e) {
            robot.localizer = null;
            robot.odometryError = e.getMessage();
        }
    }

    /**
     * Right after an autonomous: keep its odometry pose, and work out "away from the drivers" from
     * the robot's heading (it may not face the HIVE any more). False when there is nothing to keep.
     */
    private boolean restoreAutoPose() {
        double[] p = BiobuzzAuto.takeHandoff();
        if (p == null || robot.localizer == null || !hasAlliance()) return false;
        try {
            robot.localizer.setPose(new Pose(p[0], p[1], Math.toRadians(p[2])));
        } catch (RuntimeException e) {
            robot.localizer = null;
            robot.odometryError = e.getMessage();
            return false;
        }
        double awayHeading = FieldAim.startPose(TurretController.ALLIANCE)[2];
        assist.setFieldReference(robot.turret.imuHeadingDeg() - TurretController.wrap180(p[2] - awayHeading));
        return true;
    }

    /** Hand the turret the angle to our upward CELL (only used when AIM_SOURCE = ODOMETRY). */
    private void updateFieldAim(Pose pose, FieldAim.Cell cell) {
        if (pose == null) {
            robot.turret.clearFieldAim();
            telemetry.addData("Odometry OFF", robot.odometryEnabled ? robot.odometryError : "turned off with Share");
            return;
        }
        double headingDeg = Math.toDegrees(pose.heading());
        telemetry.addData("Robot Pose (in, deg)", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), headingDeg);
        if (!hasAlliance()) {
            robot.turret.clearFieldAim();
            return;
        }
        double[] goal = FieldAim.goal(TurretController.ALLIANCE, cell);
        double[] from = FieldAim.turretPosition(pose.x(), pose.y(), headingDeg);
        robot.turret.setFieldAim(from[0], from[1], headingDeg, goal[0], goal[1]);
        if (TurretController.AIM_SOURCE == TurretController.AimSource.ODOMETRY) {
            telemetry.addData("Aim Cell / Distance", "%s / %.0f in", cell,
                    Math.hypot(goal[0] - from[0], goal[1] - from[1]));
        }
    }

    /** +1 when only {@code positive} is held, -1 when only {@code negative} is held, else 0. */
    static double buttonAxis(boolean positive, boolean negative) {
        return (positive ? 1 : 0) - (negative ? 1 : 0);
    }

    static double[] drivePowers(double forward, double strafe, double turn, double scale) {
        double denominator = Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        return new double[] {
                (forward + strafe + turn) / denominator * scale,
                (forward - strafe - turn) / denominator * scale,
                (forward - strafe + turn) / denominator * scale,
                (forward + strafe - turn) / denominator * scale
        };
    }

    /** Flywheel speed for manual shooting (auto-aim off), including the trim. */
    static double manualRpm() {
        return Math.max(0, FlywheelController.DEFAULT_RPM + ShotTable.RPM_TRIM);
    }
}
