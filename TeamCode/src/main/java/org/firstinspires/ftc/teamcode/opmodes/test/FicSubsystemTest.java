package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs;

import java.util.Arrays;

/**
 * Fic Bot subsystem check: builds {@link FicBotContainer} at init and drives each subsystem from gamepad 1.
 * A = gate, LB = scoop, Y = shooter on/off at {@link #TEST_RPM}, hold RB = intake in, hold B = intake out.
 */
@TeleOp(name = "Fic Subsystem Test", group = "Fic")
public class FicSubsystemTest extends LinearOpMode {
    static final double TEST_RPM = 2800.0;   // inside the twin's shot table (2620-2910 RPM)

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        telemetry.addData("init", "ok");
        telemetry.addLine("A gate | LB scoop | Y shooter " + (int) TEST_RPM + " rpm | hold RB/B intake in/out");
        telemetry.update();

        try {
            waitForStart();
            boolean lastA = false, lastLb = false, lastY = false;
            while (opModeIsActive()) {
                robot.periodic();

                if (gamepad1.a && !lastA) robot.gate.toggle();
                if (gamepad1.left_bumper && !lastLb) robot.scoop.toggle();
                if (gamepad1.y && !lastY) robot.shooter.setTargetRPM(robot.shooter.getTargetRPM() > 0 ? 0.0 : TEST_RPM);
                lastA = gamepad1.a;
                lastLb = gamepad1.left_bumper;
                lastY = gamepad1.y;

                if (gamepad1.right_bumper) robot.intake.intakeIn();
                else if (gamepad1.b) robot.intake.intakeOut();
                else robot.intake.stop();

                LimelightIOInputs ll = robot.limelight.getInputs();
                telemetry.addData("gate", robot.gate.isOpen());
                telemetry.addData("scoop", robot.scoop.isDeployed());
                telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
                telemetry.addData("rpm ok", robot.shooter.isAtTargetRPM());
                telemetry.addData("ll", robot.limelight.isConnected());
                telemetry.addData("ll tags", Arrays.toString(robot.limelight.visibleTagIds()));
                telemetry.addData("ll fresh", robot.limelight.hasFreshResult());
                telemetry.addData("ll tx", "%.1f", ll.txDeg);
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }
}
