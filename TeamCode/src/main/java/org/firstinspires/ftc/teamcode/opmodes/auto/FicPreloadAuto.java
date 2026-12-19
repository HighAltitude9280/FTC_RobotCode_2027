package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.robot.FicHeadingHandoff;

/**
 * Fic Bot preload AUTO (plan B if the robot is late): start squared against the wall at y = 0 of this frame (shooter
 * toward the wall), drive 0.35 m to 1.0 m in front of the raised CELL's mouth (shooter toward it), shoot the preload
 * in one burst, then leave the wall.
 *
 * Poses are Pedro inches for RED with the origin at the red audience-side corner; BLUE mirrors them through the field
 * centre. Every wait has a timeout, so the robot still leaves if the shot or a path never finishes.
 *
 * The follower starts at START plus the selected field's correction (FicStartCorrection; back in init cycles the
 * field), and the first path starts there.
 */
public abstract class FicPreloadAuto extends LinearOpMode {
    /** Field centre in this frame (inches): the field is 3.5858 m wall to wall. */
    public static final double FIELD_CENTER_IN = 70.587;

    // RED poses: x, y (inches), heading (deg). The start is squared against the wall, shooter (rear) toward the wall.
    public static final double START_X_IN = 24.84, START_Y_IN = 8.46, START_HEADING_DEG = 270.0;
    public static final double SHOOT_X_IN = 24.84, SHOOT_Y_IN = 22.04, SHOOT_HEADING_DEG = 225.0;
    public static final double LEAVE_X_IN = 37.12, LEAVE_Y_IN = 33.17, LEAVE_HEADING_DEG = 225.0;

    protected abstract boolean isBlue();

    private Pose pose(double x, double y, double headingDeg) {
        PoseFactory poses = PoseFactory.degrees();
        if (!isBlue()) return poses.of(x, y, headingDeg);
        return poses.of(2 * FIELD_CENTER_IN - x, 2 * FIELD_CENTER_IN - y, (headingDeg + 180.0) % 360.0);
    }

    private String step = "init";

    @Override
    public void runOpMode() {
        Scheduler.reset();
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        Follower follower = FicPedroConstants.create(hardwareMap);   // after the container: the pods own their ports

        double[] nominal = {START_X_IN, START_Y_IN, START_HEADING_DEG};
        FicStartCorrection.reset();
        double[] corrected = FicStartCorrection.correct(nominal);
        Pose shootAt = pose(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG);
        Pose leaveTo = pose(LEAVE_X_IN, LEAVE_Y_IN, LEAVE_HEADING_DEG);
        follower.setPose(pose(corrected[0], corrected[1], corrected[2]));
        follower.update();

        boolean lastBack = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.back && !lastBack) FicStartCorrection.next();
            lastBack = gamepad1.back;
            Pose n = pose(nominal[0], nominal[1], nominal[2]);
            telemetry.addData("init", "ok (back = field)");
            telemetry.addData("field", FicStartCorrection.summary());
            telemetry.addData("START " + (isBlue() ? "BLUE" : "RED"),
                    FicStartCorrection.describe(n.x(), n.y(), Math.toDegrees(n.heading())));
            telemetry.addLine(FicStartCorrection.placement(isBlue(), nominal, 2 * FIELD_CENTER_IN));
            telemetry.addLine(FicStartCorrection.FRAME);
            telemetry.update();
            idle();
        }
        double[] chosen = FicStartCorrection.correct(nominal);   // the field may have changed in init
        if (!java.util.Arrays.equals(chosen, corrected)) {
            follower.setPose(pose(chosen[0], chosen[1], chosen[2]));
            follower.update();
        }
        Pose start = pose(chosen[0], chosen[1], chosen[2]);

        Command auto = sequential(
                instant(() -> { step = "drive"; robot.shooter.setTargetRPM(FicBotConstants.Auto.PRELOAD_RPM); }),
                race(waitMs(FicBotConstants.Auto.PATH_TIMEOUT_MS),
                        follow(follower, Paths.line(start, shootAt).linear(start, shootAt))),
                instant(() -> step = "spin up"),
                race(waitMs(FicBotConstants.Auto.SPINUP_TIMEOUT_MS), sequential(
                        waitUntil(robot.shooter::isAtTargetRPM),
                        waitMs(FicBotConstants.Auto.SETTLE_MS),
                        waitUntil(robot.shooter::isAtTargetRPM))),
                instant(() -> { step = "shoot"; robot.gate.open(); robot.intake.intakeIn(); }),
                waitMs(FicBotConstants.Auto.FEED_MS),
                instant(() -> { step = "leave"; robot.gate.close(); robot.intake.stop(); robot.shooter.stop(); }),
                race(waitMs(FicBotConstants.Auto.PATH_TIMEOUT_MS),
                        follow(follower, Paths.line(shootAt, leaveTo).constant(leaveTo))),
                instant(() -> step = "done")
        );

        try {
            if (isStopRequested()) return;

            auto.schedule();
            while (opModeIsActive()) {
                robot.periodic();
                follower.update();
                FicHeadingHandoff.save(follower.pose().x(), follower.pose().y(), follower.pose().heading(), isBlue());   // for the TeleOp's field-centric "forward"
                Scheduler.execute();
                telemetry.addData("step", step);
                telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
                telemetry.addData("pose", "%.1f %.1f %.1f", follower.pose().x(), follower.pose().y(),
                        Math.toDegrees(follower.pose().heading()));
                telemetry.update();
            }
        } finally {
            if (auto.isScheduled()) auto.cancel();
            robot.stopAll();
            follower.stop();
            follower.update();
            Scheduler.reset();
        }
    }
}
