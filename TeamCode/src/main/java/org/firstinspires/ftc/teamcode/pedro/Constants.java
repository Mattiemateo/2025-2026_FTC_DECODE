package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFrontDrive");
        c.frontRightName.set("rightFrontDrive");
        c.backLeftName.set("leftBackDrive");
        c.backRightName.set("rightBackDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // These are encoder-port names, even when pods share ports with drive motors.
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("rightBackDrive");
        c.yPodName.set("rightFrontDrive");
        c.imuName.set("imu");
        // Two Wheel Tuner, 2026-11-19: average of two runs. Ticks-to-inches agreed between runs
        // (forward 0.001940 / 0.001959, strafe 0.0056896 / 0.0056899). The offsets did not
        // (x 0.85 / 4.01, y -2.39 / -2.83), so they are averaged; measuring them with a ruler
        // (pod contact point to the robot's centre of rotation) would be more accurate.
        // Odometry Tile Test 2026-11-19: forward legs and turns in place were right, but strafe
        // legs fell short (strafe over-counted). Three test rounds (half distance, 34 of 48 in,
        // 45 of 48 in) bring strafeTicksToInches to 0.0018892, close to the forward pod and the
        // ~0.00198 goBILDA 4-Bar spec. yPodOffset (derived from the strafe pod's ticks) is scaled
        // the same way from the tuner's -2.609.
        c.xPodOffset.set(2.428);
        c.yPodOffset.set(-0.866);
        c.forwardTicksToInches.set(0.0019494);
        c.strafeTicksToInches.set(0.0018892);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
    });

    // Foresight Tuner output, 2026-12 (after the 2026-11-19 odometry calibration). Only Pedro's
    // follower (Tuning > Tests) uses this; the BIOBUZZ TeleOp and autonomous drive on their own.
    // The practice game (practice-sim) uses the max velocities and the brake/coast coefficients.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3848933991573198);
        Controller secondaryTranslationalForward = Controller.proportional(0.14220782644759106);
        Controller primaryTranslationalLateral = Controller.proportional(1.0506875975072207);
        Controller secondaryTranslationalLateral = Controller.proportional(0.38820099238925004);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.015222960968367784));
        c.brake.set(Controller.proportionalFeedforward(0.012939516823112616));

        c.headingFeedback.set(Controller.proportional(8.188459798572191));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05404904454416985, 0.0104722592417716));

        c.linearBrakeCoefficients.set(Matrix.diag(0.09841625602340393, 0.04264952891702582));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017663833727868663, 0.0026459605190973074));

        c.maxAchievableForwardVelocity.set(68.37430635158357);
        c.maxAchievableStrafeVelocity.set(34.93641139023025);
        c.naturalForwardDeceleration.set(45.803291908000894);
        c.naturalStrafeDeceleration.set(99.99542987789947);
    });

    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static TwoWheelLocalizer createLocalizer(HardwareMap hardwareMap) {
        return new TwoWheelLocalizer(hardwareMap, localizerConfig);
    }

    public static Foresight createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createAlgorithm());
    }
}
