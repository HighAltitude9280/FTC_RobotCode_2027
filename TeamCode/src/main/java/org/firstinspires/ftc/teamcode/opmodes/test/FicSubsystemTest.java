package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs;

import java.util.Arrays;

/**
 * Fic Bot subsystem check: builds {@link FicBotContainer} at init and drives each subsystem from gamepad 1.
 * Sticks = drive robot-centric (times DRIVE_SCALE), A = gate, LB = scoop, Y = shooter on/off at TEST_RPM,
 * hold RB = intake in (INTAKE_IN_POWER), hold B = intake out (INTAKE_OUT_POWER).
 * Every speed is tuned live from Panels (16-dec, Tupu); a new TEST_RPM applies while the shooter is on.
 * The Panels telemetry tab shows the gate and scoop state and the position last sent to each servo (18-dec).
 */
@Configurable   // Panels: TEST_RPM, INTAKE_IN_POWER, INTAKE_OUT_POWER, DRIVE_SCALE
@TeleOp(name = "Fic Subsystem Test", group = "Fic")
public class FicSubsystemTest extends LinearOpMode {
    public static double TEST_RPM = 2160.0;        // inside the twin's shot table (2620-2910 RPM)
    public static double INTAKE_IN_POWER = 0.8;    // both intake motors (intake1, intake2)
    public static double INTAKE_OUT_POWER = -0.6;
    public static boolean INVERT_INTAKE1 = false;   // flip intake1 against its constant direction
    public static boolean INVERT_INTAKE2 = false;  // flip intake2 against its constant direction
    public static double DRIVE_SCALE = 0.5;

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        org.firstinspires.ftc.teamcode.util.FicCurrentMonitor amps =
                new org.firstinspires.ftc.teamcode.util.FicCurrentMonitor(hardwareMap, "FicSubsystemTest");
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addData("init", "ok");
        telemetry.addLine("sticks drive | A gate | LB scoop | Y shooter | hold RB/B intake in/out | speeds in Panels");
        telemetry.update();

        try {
            waitForStart();
            boolean lastA = false, lastLb = false, lastY = false, shooterOn = false;
            while (opModeIsActive()) {
                robot.periodic();

                if (gamepad1.a && !lastA) robot.gate.toggle();
                if (gamepad1.left_bumper && !lastLb) robot.scoop.toggle();
                if (gamepad1.y && !lastY) shooterOn = !shooterOn;
                robot.shooter.setTargetRPM(shooterOn ? TEST_RPM : 0.0);   // every loop: a Panels change applies at once
                lastA = gamepad1.a;
                lastLb = gamepad1.left_bumper;
                lastY = gamepad1.y;

                robot.intake.setInverted(INVERT_INTAKE1, INVERT_INTAKE2);
                if (gamepad1.right_bumper) robot.intake.setPower(INTAKE_IN_POWER);
                else if (gamepad1.b) robot.intake.setPower(INTAKE_OUT_POWER);
                else robot.intake.stop();
                robot.drivetrain.driveRobotCentric(-gamepad1.left_stick_y * DRIVE_SCALE,
                        gamepad1.left_stick_x * DRIVE_SCALE, gamepad1.right_stick_x * DRIVE_SCALE);

                amps.update();
                amps.addTelemetry(telemetry);
                LimelightIOInputs ll = robot.limelight.getInputs();
                telemetry.addData("gate", robot.gate.isOpen());
                telemetry.addData("gate position", "%.3f", robot.gate.getPosition());
                telemetry.addData("scoop", robot.scoop.isDeployed());
                telemetry.addData("scoop position", "%.3f", robot.scoop.getPosition());
                // Panels telemetry tab: the same four, sent by panels.update() below
                panels.addData("gate", robot.gate.isOpen());
                panels.addData("gate position", robot.gate.getPosition());
                panels.addData("scoop", robot.scoop.isDeployed());
                panels.addData("scoop position", robot.scoop.getPosition());
                telemetry.addData("target rpm", "%.0f", shooterOn ? TEST_RPM : 0.0);
                telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
                telemetry.addData("intake in/out", "%.2f / %.2f", INTAKE_IN_POWER, INTAKE_OUT_POWER);
                telemetry.addData("intake inverted 1/2", "%b / %b", INVERT_INTAKE1, INVERT_INTAKE2);
                telemetry.addData("drive scale", "%.2f", DRIVE_SCALE);
                telemetry.addData("rpm ok", robot.shooter.isAtTargetRPM());
                telemetry.addData("ll", robot.limelight.isConnected());
                telemetry.addData("ll tags", Arrays.toString(robot.limelight.visibleTagIds()));
                telemetry.addData("ll fresh", robot.limelight.hasFreshResult());
                telemetry.addData("ll tx", "%.1f", ll.txDeg);
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                panels.update();
                telemetry.update();
            }
        } finally {
            amps.close();
            robot.stopAll();
        }
    }
}
