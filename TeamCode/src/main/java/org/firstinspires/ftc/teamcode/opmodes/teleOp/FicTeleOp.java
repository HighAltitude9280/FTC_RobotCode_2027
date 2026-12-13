package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.controllerProfiles.FicDriverProfile;
import org.firstinspires.ftc.teamcode.controllerProfiles.FicOperatorProfile;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

@TeleOp(name = "FicTeleOp", group = "Fic")
public class FicTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {

        Scheduler.reset();

        FicBotContainer robot = new FicBotContainer(hardwareMap);

        FicDriverProfile driver =
                new FicDriverProfile(gamepad1, robot);

        FicOperatorProfile operator =
                new FicOperatorProfile(gamepad2, robot);

        try {
            telemetry.addData("init", "ok");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            driver.start();

            while (opModeIsActive()) {

                robot.periodic();
                driver.update();
                operator.update();
                driver.updateIntake(operator.isReverseRequested());

                Scheduler.execute();

                telemetry.addData("shooter_rpm",
                        robot.shooter.getCurrentRPM());

                telemetry.addData("shooter_target",
                        robot.shooter.getTargetRPM());

                telemetry.addData("shooter_ready",
                        robot.shooter.isAtTargetRPM());

                telemetry.addData("heading",
                        robot.drivetrain.getHeadingDegrees());

                telemetry.addData("scoop",
                        robot.scoop.isDeployed());

                telemetry.update();
            }

        } finally {
            driver.stop();
            operator.stop();
            robot.stopAll();
            Scheduler.reset();
        }
    }
}
