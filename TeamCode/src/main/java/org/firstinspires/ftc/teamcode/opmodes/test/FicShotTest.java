package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot burst test: the robot stays where it was placed (aimed at the raised CELL), the flywheel runs at a target
 * RPM the driver sets, and A fires one burst exactly as the AUTOs do (wait for the RPM to settle, open the gate and
 * feed for {@link #FEED_S}, close). Used to measure the burst on the robot (Kanban 4.4) and in the twin (3.8).
 *
 * Gamepad 1 after START: dpad up/down = target RPM +-{@link #STEP_RPM}; right/left bumper = +-{@link #BIG_STEP_RPM};
 * A = burst; B = flywheel off.
 */
@TeleOp(name = "Fic Shot Test", group = "Fic")
public class FicShotTest extends LinearOpMode {
    public static final double DEFAULT_RPM = 2000.0;
    public static final double STEP_RPM = 10.0, BIG_STEP_RPM = 100.0;
    /** Same burst timing as the AUTOs (FicThreeTipAuto): settle on speed, then feed. */
    public static final double SETTLE_S = 0.15, SPINUP_MAX_S = 3.0, FEED_S = 1.0;

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        telemetry.addLine("Fic Shot Test: dpad +-10 rpm, bumpers +-100, A burst, B flywheel off");
        telemetry.update();
        double rpm = DEFAULT_RPM;
        int bursts = 0;
        ElapsedTime clock = new ElapsedTime();
        try {
            waitForStart();
            clock.reset();
            robot.shooter.setTargetRPM(rpm);
            boolean lastUp = false, lastDown = false, lastRb = false, lastLb = false, lastA = false, lastB = false;
            while (opModeIsActive()) {
                robot.periodic();
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, rb = gamepad1.right_bumper,
                        lb = gamepad1.left_bumper, a = gamepad1.a, b = gamepad1.b;
                double before = rpm;
                if (up && !lastUp) rpm += STEP_RPM;
                if (down && !lastDown) rpm -= STEP_RPM;
                if (rb && !lastRb) rpm += BIG_STEP_RPM;
                if (lb && !lastLb) rpm -= BIG_STEP_RPM;
                rpm = Math.max(0.0, rpm);
                if (rpm != before) robot.shooter.setTargetRPM(rpm);
                if (b && !lastB) robot.shooter.stop();
                if (a && !lastA) {
                    robot.shooter.setTargetRPM(rpm);
                    burst(robot, clock, ++bursts);
                }
                lastUp = up; lastDown = down; lastRb = rb; lastLb = lb; lastA = a; lastB = b;
                show(robot, clock, rpm, bursts, "idle");
            }
        } finally {
            robot.stopAll();
        }
    }

    private void burst(FicBotContainer robot, ElapsedTime clock, int n) {
        ElapsedTime w = new ElapsedTime();
        double settled = -1;
        while (opModeIsActive() && w.seconds() < SPINUP_MAX_S) {
            robot.periodic();
            if (robot.shooter.isAtTargetRPM()) {
                if (settled < 0) settled = w.seconds();
                if (w.seconds() - settled >= SETTLE_S) break;
            } else settled = -1;
            show(robot, clock, robot.shooter.getTargetRPM(), n - 1, "spin-up");
        }
        telemetry.addData("burst", "%d open at t=%.2f rpm=%.0f", n, clock.seconds(), robot.shooter.getCurrentRPM());
        robot.gate.open();
        robot.intake.intakeIn();
        ElapsedTime f = new ElapsedTime();
        while (opModeIsActive() && f.seconds() < FEED_S) {
            robot.periodic();
            show(robot, clock, robot.shooter.getTargetRPM(), n, "feed");
        }
        robot.gate.close();
        robot.intake.stop();
    }

    private void show(FicBotContainer robot, ElapsedTime clock, double target, int bursts, String state) {
        telemetry.addData("state", state);
        telemetry.addData("t", "%.2f", clock.seconds());
        telemetry.addData("target rpm", "%.0f", target);
        telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
        telemetry.addData("bursts", "%d", bursts);
        telemetry.update();
    }
}
