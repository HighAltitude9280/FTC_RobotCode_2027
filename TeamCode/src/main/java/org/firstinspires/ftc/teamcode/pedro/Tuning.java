package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.revhub.localizers.ThreeWheelIMULocalizer;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelIMUTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelTuner;

public class Tuning {
    // Tuners go here
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure threeWheelIMUTuner() {
        return new ThreeWheelIMUTuner();
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new ThreeWheelLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), (hardwareMap -> new ThreeWheelLocalizer(hardwareMap, Constants.localizerConfig)), () -> new Foresight(Constants.foresightConfig));
    }

    @Tuner
    public static Procedure threeWheelTuner() {
        return new ThreeWheelTuner();
    }

    // Fic Bot (Kanban 4.3): the same tuners on the Fic's pods, drivetrain and follower (FicPedroConstants). What they
    // print goes into FicPedroConstants (localizerConfig through FicBotConstants.Odometry, foresightConfig), not into
    // the v1 Constants above. The mecanum tuner asks for the motor names, which are the same on both robots.

    @Tuner
    public static Procedure ficThreeWheelTuner() {
        return new ThreeWheelTuner("Fic Three Wheel Tuner", FicBotConstants.Odometry.LEFT_ENCODER_NAME,
                FicBotConstants.Odometry.RIGHT_ENCODER_NAME, FicBotConstants.Odometry.STRAFE_ENCODER_NAME);
    }

    @Tuner
    public static Procedure ficForesightTuner() {
        return new ForesightTuner("Fic Foresight Tuner", FicPedroConstants::localizer,
                (hardwareMap) -> new Mecanum(hardwareMap, FicPedroConstants.drivetrainConfig));
    }

    @Tuner
    public static Procedure ficTests() {
        return new Tests("Fic Tests", hardwareMap -> new Mecanum(hardwareMap, FicPedroConstants.drivetrainConfig),
                FicPedroConstants::localizer, () -> new Foresight(FicPedroConstants.foresightConfig));
    }
}
