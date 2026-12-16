package org.firstinspires.ftc.teamcode.opmodes.test;

import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Fic Bot odometry check: drive robot-centric with gamepad 1 (left stick move, right stick turn) and read the pose the
 * three pods give through Pedro's localizer, from (0, 0, 0) at START. Inches and degrees, Pedro's frame.
 * A = mark (writes a "mark" event to the log: press it with the robot still at each tape mark, Kanban 4.2).
 * Every loop goes to a {@link RunLog} (file name on the telemetry; the APK's commit and the pod constants in its header).
 */
@TeleOp(name = "Fic Odometry Test", group = "Fic")
public class FicOdometryTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        ThreeWheelLocalizer odometry = FicPedroConstants.localizer(hardwareMap);   // after the container: pods own their ports' encoders
        RunLog log = RunLog.open("FicOdometryTest", "event", "marks", "x_in", "y_in", "h_deg", "drive_y", "drive_x",
                "turn");
        log.header("pod_inches_per_count", FicBotConstants.Odometry.POD_INCHES_PER_COUNT)
                .header("left_pod_y_in", FicBotConstants.Odometry.LEFT_POD_Y_IN)
                .header("right_pod_y_in", FicBotConstants.Odometry.RIGHT_POD_Y_IN)
                .header("strafe_pod_x_in", FicBotConstants.Odometry.STRAFE_POD_X_IN)
                .header("encoder_dirs", FicBotConstants.Odometry.LEFT_ENCODER_DIRECTION + "/"
                        + FicBotConstants.Odometry.RIGHT_ENCODER_DIRECTION + "/"
                        + FicBotConstants.Odometry.STRAFE_ENCODER_DIRECTION);
        telemetry.addData("init", "ok");
        telemetry.addData("log", log.fileName());
        telemetry.update();
        int marks = 0;
        boolean lastA = false;

        try {
            waitForStart();
            odometry.reset();
            while (opModeIsActive()) {
                robot.periodic();
                odometry.update();
                double dy = -gamepad1.left_stick_y, dx = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
                robot.drivetrain.driveRobotCentric(dy, dx, turn);
                boolean a = gamepad1.a;
                String event = a && !lastA ? "mark" : "";
                if (!event.isEmpty()) marks++;
                lastA = a;
                log.row(event, marks, odometry.state().pose().x(), odometry.state().pose().y(),
                        Math.toDegrees(odometry.state().pose().heading()), dy, dx, turn);
                if (!event.isEmpty()) log.flush();

                telemetry.addData("odo x", "%.3f", odometry.state().pose().x());
                telemetry.addData("odo y", "%.3f", odometry.state().pose().y());
                telemetry.addData("odo h", "%.3f", Math.toDegrees(odometry.state().pose().heading()));
                telemetry.addData("marks", marks);
                telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
                telemetry.update();
            }
        } finally {
            robot.stopAll();
            log.close();
        }
    }
}
