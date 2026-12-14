package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot AutoShoot test (Kanban 3.4): hold RT to run {@link FicAutoShoot} (turn onto the raised CELL with the
 * Limelight, then the burst of 4); release RT to cancel. Otherwise the left stick drives and the right stick turns,
 * robot-centric. Telemetry shows every step so far (state@t/rpm) the aim error, and every tag in view as id:tx/ty, which is how
 * {@link FicAutoShoot#AIM_TX_A_DEG}, {@link FicAutoShoot#AIM_TX_B_DEG} and {@link FicAutoShoot#RAISED_TY_DEG} are calibrated: place the robot at the AUTO's
 * shot pose for a CELL and read each tag's tx and ty.
 *
 * Init: X = BLUE, B = RED (default RED); Y = RPM by distance on, A = off (default {@link FicAutoShoot#USE_RPM_TABLE}).
 * The telemetry shows the distance read and the RPM asked for.
 */
@TeleOp(name = "Fic AutoShoot Test", group = "Fic")
public class FicAutoShootTest extends LinearOpMode {
    public static final double TRIGGER = 0.5;

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        boolean blue = false, table = FicAutoShoot.USE_RPM_TABLE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) blue = true;
            if (gamepad1.b) blue = false;
            if (gamepad1.y) table = true;
            if (gamepad1.a) table = false;
            telemetry.addData("alliance", blue ? "BLUE" : "RED");
            telemetry.addData("rpm_table", table ? "ON" : "OFF");
            telemetry.addLine("Hold RT: AutoShoot; release: cancel");
            telemetry.update();
            idle();
        }
        FicAutoShoot shoot = new FicAutoShoot(robot, blue);
        shoot.setUseRpmTable(table);
        ElapsedTime clock = new ElapsedTime();
        FicAutoShoot.State last = shoot.state();
        int shots = 0;
        StringBuilder events = new StringBuilder();
        try {
            while (opModeIsActive()) {
                robot.periodic();
                boolean held = gamepad1.right_trigger > TRIGGER;
                FicAutoShoot.State s = shoot.update(held);
                if (s == FicAutoShoot.State.IDLE && !held)
                    robot.drivetrain.driveRobotCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                if (s != last) {
                    if (s == FicAutoShoot.State.DONE) shots++;
                    events.append(String.format(java.util.Locale.US, "%s@%.2f/%.0f ", s, clock.seconds(),
                            robot.shooter.getCurrentRPM()));
                    last = s;
                }
                telemetry.addData("events", events.toString().trim());
                telemetry.addData("autoshoot", s);
                telemetry.addData("t", "%.2f", clock.seconds());
                telemetry.addData("aim_err", "%.2f", shoot.lastErrDeg());
                telemetry.addData("target", shoot.targetCell());
                telemetry.addData("rpm_table", shoot.usesRpmTable() ? "ON" : "OFF");
                telemetry.addData("dist_m", "%.3f", shoot.lastDistanceM());
                telemetry.addData("rpm_asked", "%.0f", shoot.lastRpm());
                StringBuilder tags = new StringBuilder();
                for (int id : robot.limelight.visibleTagIds())
                    tags.append(String.format(java.util.Locale.US, "%d:%.2f/%.2f ", id, robot.limelight.tagTxDeg(id),
                            robot.limelight.tagTyDeg(id)));
                telemetry.addData("tags", tags.toString().trim());
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
                telemetry.addData("shots", "%d", shots);
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }
}
