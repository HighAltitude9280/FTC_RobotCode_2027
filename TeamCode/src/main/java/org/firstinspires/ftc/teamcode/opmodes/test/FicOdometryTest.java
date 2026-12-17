package org.firstinspires.ftc.teamcode.opmodes.test;

import com.pedropathing.localization.Localizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Fic Bot odometry check: drive robot-centric with gamepad 1 (left stick move, right stick turn) and read the pose the
 * Fic's localizer gives (FicPedroConstants.localizer: pods for x and y, the IMU for heading), from (0, 0, 0) at START.
 * Inches and degrees, Pedro's frame. (Logs before code commit "FicImuLocalizer" have Pedro's pods-only pose here.)
 * A = mark (writes a "mark" event to the log: press it with the robot still at each tape mark, Kanban 4.2).
 * B = flywheels on/off at {@link #SHOT_RPM}, to see the IMU and the pods with the shooter's vibration (robot still).
 * Dpad up/down = flywheel target +-250 RPM (1000-3000), to see whether the IMU's drift follows the flywheel speed.
 * The Control Hub IMU's yaw goes in the log too (imu_deg, unwrapped), the reference for the pods' heading in a spin,
 * and so do the raw counts of the three pods (enc_l, enc_r, enc_s, before the direction signs in the header), so the
 * pods-only, IMU and fused headings can be compared offline from the same run.
 * Every loop goes to a {@link RunLog} (file name on the telemetry; the APK's commit and the pod constants in its header).
 */
@TeleOp(name = "Fic Odometry Test", group = "Fic")
public class FicOdometryTest extends LinearOpMode {
    /** Flywheel target for the vibration check [supuesto]: the twin's 1.2 m shot at eta 0.50 is 2150 RPM. */
    public static final double SHOT_RPM = 2150.0;
    public static final double RPM_STEP = 250.0, RPM_MIN = 1000.0, RPM_MAX = 3000.0;

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        Localizer odometry = FicPedroConstants.localizer(hardwareMap);   // after the container: pods own their ports' encoders
        // Hub orientation from FicBotConstants (USB up, logo right). Still, pitch and roll must read ~0; if not, it is wrong.
        IMU imu = hardwareMap.get(IMU.class, FicBotConstants.Drivetrain.IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(FicBotConstants.Drivetrain.IMU_LOGO,
                FicBotConstants.Drivetrain.IMU_USB)));
        DcMotorEx encL = hardwareMap.get(DcMotorEx.class, FicBotConstants.Odometry.LEFT_ENCODER_NAME);
        DcMotorEx encR = hardwareMap.get(DcMotorEx.class, FicBotConstants.Odometry.RIGHT_ENCODER_NAME);
        DcMotorEx encS = hardwareMap.get(DcMotorEx.class, FicBotConstants.Odometry.STRAFE_ENCODER_NAME);
        RunLog log = RunLog.open("FicOdometryTest", "event", "marks", "x_in", "y_in", "h_deg", "drive_y", "drive_x",
                "turn", "imu_deg", "imu_pitch", "imu_roll", "enc_l", "enc_r", "enc_s", "shooter_on", "target_rpm", "flywheel_rpm");
        log.header("pod_inches_per_count", FicBotConstants.Odometry.POD_INCHES_PER_COUNT)
                .header("left_pod_y_in", FicBotConstants.Odometry.LEFT_POD_Y_IN)
                .header("right_pod_y_in", FicBotConstants.Odometry.RIGHT_POD_Y_IN)
                .header("strafe_pod_x_in", FicBotConstants.Odometry.STRAFE_POD_X_IN)
                .header("localizer", odometry.getClass().getSimpleName())
                .header("forward_pod_scale", FicBotConstants.Odometry.FORWARD_POD_SCALE)
                .header("strafe_pod_scale", FicBotConstants.Odometry.STRAFE_POD_SCALE)
                .header("imu_turn_scale", FicBotConstants.Odometry.IMU_TURN_SCALE)
                .header("flywheel_imu_drift_deg_per_min", FicBotConstants.Odometry.FLYWHEEL_IMU_DRIFT_DEG_PER_MIN)
                .header("encoder_dirs", FicBotConstants.Odometry.LEFT_ENCODER_DIRECTION + "/"
                        + FicBotConstants.Odometry.RIGHT_ENCODER_DIRECTION + "/"
                        + FicBotConstants.Odometry.STRAFE_ENCODER_DIRECTION);
        telemetry.addData("init", "ok");
        telemetry.addData("log", log.fileName());
        telemetry.update();
        int marks = 0;
        boolean lastA = false, lastB = false, shooterOn = false, lastUp = false, lastDown = false;
        double targetRpm = SHOT_RPM;

        try {
            waitForStart();
            imu.resetYaw();
            odometry.reset();   // after resetYaw: the localizer takes the IMU's yaw now as its reference
            double lastYaw = 0.0, imuUnwrapped = 0.0;
            while (opModeIsActive()) {
                robot.periodic();
                odometry.update();
                double dy = -gamepad1.left_stick_y, dx = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
                robot.drivetrain.driveRobotCentric(dy, dx, turn);
                boolean a = gamepad1.a;
                String event = a && !lastA ? "mark" : "";
                if (!event.isEmpty()) marks++;
                lastA = a;
                boolean b = gamepad1.b;
                if (b && !lastB) {
                    shooterOn = !shooterOn;
                    if (shooterOn) robot.shooter.setTargetRPM(targetRpm); else robot.shooter.stop();
                    event = shooterOn ? "shooter_on" : "shooter_off";
                }
                lastB = b;
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                if ((up && !lastUp) || (down && !lastDown)) {
                    targetRpm = Math.max(RPM_MIN, Math.min(RPM_MAX, targetRpm + (up ? RPM_STEP : -RPM_STEP)));
                    if (shooterOn) robot.shooter.setTargetRPM(targetRpm);
                    event = "rpm";
                }
                lastUp = up;
                lastDown = down;
                YawPitchRollAngles ypr = imu.getRobotYawPitchRollAngles();
                double yaw = ypr.getYaw(AngleUnit.DEGREES);
                double dYaw = yaw - lastYaw;
                if (dYaw > 180) dYaw -= 360; else if (dYaw < -180) dYaw += 360;
                imuUnwrapped += dYaw;
                lastYaw = yaw;
                log.row(event, marks, odometry.state().pose().x(), odometry.state().pose().y(),
                        Math.toDegrees(odometry.state().pose().heading()), dy, dx, turn, imuUnwrapped,
                        ypr.getPitch(AngleUnit.DEGREES), ypr.getRoll(AngleUnit.DEGREES),
                        encL.getCurrentPosition(), encR.getCurrentPosition(), encS.getCurrentPosition(), shooterOn ? 1 : 0, targetRpm,
                        robot.shooter.getCurrentRPM());
                if (!event.isEmpty()) log.flush();

                telemetry.addData("odo x", "%.3f", odometry.state().pose().x());
                telemetry.addData("odo y", "%.3f", odometry.state().pose().y());
                telemetry.addData("odo h", "%.3f", Math.toDegrees(odometry.state().pose().heading()));
                telemetry.addData("imu h (unwrapped)", "%.1f", imuUnwrapped);
                telemetry.addData("imu pitch / roll (~0 if mounted right)", "%.1f / %.1f",
                        ypr.getPitch(AngleUnit.DEGREES), ypr.getRoll(AngleUnit.DEGREES));
                telemetry.addData("marks", marks);
                telemetry.addData("flywheels (B, dpad +-250)", "%s  target %.0f  now %.0f RPM", shooterOn ? "ON" : "off",
                        targetRpm, robot.shooter.getCurrentRPM());
                telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
                telemetry.update();
            }
        } finally {
            robot.stopAll();
            log.close();
        }
    }
}
