package org.firstinspires.ftc.teamcode.opmodes.test;

import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot odometry check: drive robot-centric with gamepad 1 (left stick move, right stick turn) and read the pose the
 * three pods give through Pedro's localizer, from (0, 0, 0) at START. Inches and degrees, Pedro's frame.
 */
@TeleOp(name = "Fic Odometry Test", group = "Fic")
public class FicOdometryTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        ThreeWheelLocalizer odometry = FicPedroConstants.localizer(hardwareMap);   // after the container: pods own their ports' encoders
        telemetry.addData("init", "ok");
        telemetry.update();

        try {
            waitForStart();
            odometry.reset();
            while (opModeIsActive()) {
                robot.periodic();
                odometry.update();
                robot.drivetrain.driveRobotCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

                telemetry.addData("odo x", "%.3f", odometry.state().pose().x());
                telemetry.addData("odo y", "%.3f", odometry.state().pose().y());
                telemetry.addData("odo h", "%.3f", Math.toDegrees(odometry.state().pose().heading()));
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }
}
