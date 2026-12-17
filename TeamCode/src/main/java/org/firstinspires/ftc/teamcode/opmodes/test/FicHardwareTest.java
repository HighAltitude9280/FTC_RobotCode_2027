package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotHardware;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainIOInputs;
import org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterIOInputs;

/**
 * Fic Bot hardware check, for configuring the hubs. Builds the whole IO layer from FicBotConstants, so a wrong device
 * name throws at INIT. Then moves one device at a time:
 *   dpad up/down: choose the device;
 *   left stick Y (up = +): power of the chosen drive motor or the intake, capped at MAX_POWER;
 *   A: toggle the chosen servo, or the shooter at SHOOTER_TEST_RPM.
 * Telemetry shows every encoder (the odometry pods share the lf, rf and intake ports), the shooter RPM, both servos,
 * the Limelight, the heading and the battery voltage.
 */
@Configurable   // Panels: MAX_POWER, SHOOTER_TEST_RPM (16-dec, Tupu)
@TeleOp(name = "Test: Fic hardware", group = "test")
public class FicHardwareTest extends LinearOpMode {
    static final String[] DEVICES = {"lf", "lr", "rr", "rf", "shooter", "intake1", "gate", "scoop"};
    public static double MAX_POWER = 0.5;
    public static double SHOOTER_TEST_RPM = 3000;
    public static boolean INVERT_INTAKE1 = false;   // flip intake1 against its constant direction
    public static boolean INVERT_INTAKE2 = false;   // flip intake2 against its constant direction
    static final String VOLTAGE_SENSOR = "Control Hub";

    @Override
    public void runOpMode() {
        FicBotHardware hw = new FicBotHardware(hardwareMap);
        String[] encoderNames = {
                FicBotConstants.Drivetrain.FRONT_LEFT_NAME, FicBotConstants.Drivetrain.BACK_LEFT_NAME,
                FicBotConstants.Drivetrain.BACK_RIGHT_NAME, FicBotConstants.Drivetrain.FRONT_RIGHT_NAME,
                FicBotConstants.Shooter.LEADER_NAME, FicBotConstants.Shooter.FOLLOWER_NAME,
                FicBotConstants.IntakeIndexer.MOTOR_NAME, FicBotConstants.Odometry.STRAFE_ENCODER_NAME};
        DcMotorEx[] encoders = new DcMotorEx[encoderNames.length];
        for (int i = 0; i < encoders.length; i++) encoders[i] = hardwareMap.get(DcMotorEx.class, encoderNames[i]);
        hardwareMap.voltageSensor.get(VOLTAGE_SENSOR);
        hw.limelight.start();
        telemetry.addData("built", "ok");
        telemetry.update();
        waitForStart();

        DrivetrainIOInputs drive = new DrivetrainIOInputs();
        ShooterIOInputs shooter = new ShooterIOInputs();
        LimelightIOInputs ll = new LimelightIOInputs();
        int selected = 0;
        boolean shooterOn = false;
        while (opModeIsActive()) {
            if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % DEVICES.length;
            if (gamepad1.dpadUpWasPressed()) selected = (selected + DEVICES.length - 1) % DEVICES.length;
            String device = DEVICES[selected];
            double power = Math.max(-MAX_POWER, Math.min(MAX_POWER, -gamepad1.left_stick_y * MAX_POWER));
            boolean toggle = gamepad1.aWasPressed();

            hw.drivetrain.setMotorPowers(
                    device.equals("lf") ? power : 0, device.equals("rf") ? power : 0,
                    device.equals("lr") ? power : 0, device.equals("rr") ? power : 0);
            hw.intakeIndexer.setInverted(INVERT_INTAKE1, INVERT_INTAKE2);
            hw.intakeIndexer.setIntakeMotorPower(device.equals("intake1") ? power : 0);
            if (toggle && device.equals("shooter")) shooterOn = !shooterOn;
            if (toggle && device.equals("gate")) hw.gate.setOpen(!hw.gate.isOpen());
            if (toggle && device.equals("scoop")) hw.scoop.setDeployed(!hw.scoop.isDeployed());
            if (shooterOn) hw.shooter.setTargetRPM(SHOOTER_TEST_RPM); else hw.shooter.stop();

            hw.drivetrain.updateInputs(drive);
            hw.shooter.updateInputs(shooter);
            hw.limelight.updateInputs(ll);
            telemetry.addData("device", device);
            telemetry.addData("power", "%.2f", power);
            for (int i = 0; i < encoders.length; i++) telemetry.addData("enc " + encoderNames[i], encoders[i].getCurrentPosition());
            telemetry.addData("intake inverted 1/2", "%b / %b", INVERT_INTAKE1, INVERT_INTAKE2);
            telemetry.addData("rpm", "%.0f", shooter.currentRPM);
            telemetry.addData("gate", hw.gate.isOpen());
            telemetry.addData("scoop", hw.scoop.isDeployed());
            telemetry.addData("ll", ll.connected);
            telemetry.addData("ll tags", ll.tagIds.length);
            telemetry.addData("heading", "%.1f", drive.headingDegrees);
            telemetry.addData("volts", "%.2f", hardwareMap.voltageSensor.get(VOLTAGE_SENSOR).getVoltage());
            telemetry.update();
        }
        hw.drivetrain.stop();
        hw.shooter.stop();
        hw.intakeIndexer.stop();
        hw.limelight.stop();
    }
}
