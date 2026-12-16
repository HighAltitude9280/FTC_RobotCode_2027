package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Pedro for the Fic Bot: three dead-wheel pods on the motor ports of {@link FicBotConstants.Odometry} and the mecanum
 * of {@link FicBotConstants.Drivetrain}. The path follower gains start as the v1 robot's ({@link Constants}) until the
 * Fic is tuned (Kanban 4.3) [supuesto]: the "Fic Foresight Tuner" (pedro/Tuning) prints the Fic's, which replace
 * {@link #foresightConfig} here.
 */
public class FicPedroConstants {
    /** The Fic's follower gains. Today the v1 robot's [supuesto]; paste the Fic Foresight Tuner's output here (4.3). */
    public static ForesightConfig foresightConfig = Constants.foresightConfig;

    public static Follower create(HardwareMap h) {
        return new Follower(
                localizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static ThreeWheelLocalizer localizer(HardwareMap h) {
        return new ThreeWheelLocalizer(h, localizerConfig);
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(FicBotConstants.Drivetrain.FRONT_LEFT_NAME);
        c.frontRightName.set(FicBotConstants.Drivetrain.FRONT_RIGHT_NAME);
        c.backLeftName.set(FicBotConstants.Drivetrain.BACK_LEFT_NAME);
        c.backRightName.set(FicBotConstants.Drivetrain.BACK_RIGHT_NAME);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);   // [supuesto] same as the v1 robot
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set(FicBotConstants.Odometry.LEFT_ENCODER_NAME);
        c.rightEncoderName.set(FicBotConstants.Odometry.RIGHT_ENCODER_NAME);
        c.strafeEncoderName.set(FicBotConstants.Odometry.STRAFE_ENCODER_NAME);
        c.leftPodY.set(FicBotConstants.Odometry.LEFT_POD_Y_IN);
        c.rightPodY.set(FicBotConstants.Odometry.RIGHT_POD_Y_IN);
        c.strafePodX.set(FicBotConstants.Odometry.STRAFE_POD_X_IN);
        c.forwardTicksToInches.set(FicBotConstants.Odometry.POD_INCHES_PER_COUNT);
        c.strafeTicksToInches.set(FicBotConstants.Odometry.POD_INCHES_PER_COUNT);
        c.turnTicksToRadians.set(FicBotConstants.Odometry.POD_INCHES_PER_COUNT);   // ideal pods: Pedro divides by the pod spacing
        c.leftEncoderDirection.set(FicBotConstants.Odometry.LEFT_ENCODER_DIRECTION);
        c.rightEncoderDirection.set(FicBotConstants.Odometry.RIGHT_ENCODER_DIRECTION);
        c.strafeEncoderDirection.set(FicBotConstants.Odometry.STRAFE_ENCODER_DIRECTION);
    });
}
