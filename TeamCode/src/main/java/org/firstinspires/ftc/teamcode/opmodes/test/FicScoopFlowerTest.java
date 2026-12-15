package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot pala test at a FLOWER: place the robot square to the FLOWER, its front about {@link #START_GAP_M} away, and
 * press A. The robot runs the intake, lowers the pala, drives in at about {@link #APPROACH_MPS} (open loop at the
 * approach power, set in init), keeps driving through the contact, pushes for
 * {@link #PUSH_S}, optionally backs off and drives in again (an unjam move), backs out {@link #STOW_BACK_M}, then
 * stows the pala and stops.
 * Timed, open loop: the same sequence runs in the twin and on the robot.
 *
 * Gamepad 1 in init: dpad left = pala A (one servo), dpad right = pala B (two servos), dpad up/down = approach
 * power +-{@link #POWER_STEP}. After START: A = run once; X = unjam move on/off; Y = collect move on/off (drive in
 * again with the pala up after stowing); B = abort (stow, stop).
 */
@TeleOp(name = "Fic Scoop Flower Test", group = "Fic")
public class FicScoopFlowerTest extends LinearOpMode {
    /** Front to the FLOWER's lower ring when A is pressed (from a match video: ~0.35 m). */
    public static final double START_GAP_M = 0.35;
    /** Approach speed seen in a match video (~0.45 m/s, +-50 %). */
    public static final double APPROACH_MPS = 0.45;
    /**
     * Open-loop drive power that gives about {@link #APPROACH_MPS}. Power / free speed (2.37 m/s, 104 mm mecanum at 435
     * rpm) is not enough: under load the drive covers less, and a short timed approach ends before the contact, so the
     * pala used to reach the FLOWER at a quarter of the speed. Measured in the twin [calculo, twin]; on the robot,
     * check the speed on video and adjust with dpad up/down.
     */
    public static final double APPROACH_POWER = 0.30;     // twin, open field: 0.25 -> 0.35 m/s, 0.35 -> 0.51, 0.45 -> 0.67
    public static final double POWER_STEP = 0.05;
    /** Keep the approach power this long past the nominal arrival, so the contact happens at speed [supuesto]. */
    public static final double APPROACH_EXTRA_S = 0.4;
    /** Time for the pala to get down before driving: 123.2 deg at 0.25 s/60 deg = 0.51 s, plus margin [supuesto]. */
    public static final double DEPLOY_S = 0.6;
    /** Pala B: 173.7 deg at 0.25 s/60 deg = 0.72 s, plus margin [supuesto]. */
    public static final double DEPLOY_DUAL_S = 0.8;
    /** Keep pushing against the FLOWER after reaching it [supuesto]. */
    public static final double PUSH_S = 0.8;
    public static final double PUSH_POWER = 0.10;          // [supuesto] light push, no wheel spin
    /** Unjam: back off this far and drive in again, this many times [supuesto]. */
    public static final double UNJAM_BACK_M = 0.05;
    public static final int UNJAM_TIMES = 2;
    /**
     * Back out this far before stowing. Down, the bar reaches ~0.16 m past the front and slides into the FLOWER's
     * Retrieval Opening; raised there, it hooks the underside of the middle ring (97 mm up) and the servo stalls
     * (seen in the twin with both palas). The robot stops ~0.10 m short of the ring, so back out 0.20 m at the
     * approach power (never less than {@link #APPROACH_POWER}) to take the bar's leading edge past the ring's outer
     * edge, with margin [calculo, twin].
     */
    public static final double STOW_BACK_M = 0.20;
    /** Pala B: its high pivot swings the bar ~0.08 m forward on the way up (0.17 m past the front at most), and its
     * shorter bar lets the robot get ~0.08 m closer: back out 0.30 m [calculo, twin]. */
    public static final double STOW_BACK_DUAL_M = 0.30;
    /** Collect: after stowing, drive back in with the intake this much past the back-out distance [supuesto]. */
    public static final double COLLECT_EXTRA_S = 0.3;
    /** Keep the intake running after the pala goes up, for the last POLLEN in the mouth [supuesto]. */
    public static final double TAIL_S = 1.0;

    private boolean unjam = true;
    private boolean collect = true;
    private boolean dual = false;
    private double approachPower = APPROACH_POWER;

    @Override
    public void runOpMode() {
        // Init: pick the pala. dpad left = A (one servo), dpad right = B (two servos, needs "scoopRight" configured).
        boolean lastUp = false, lastDown = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) dual = false;
            if (gamepad1.dpad_right) dual = true;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (up && !lastUp) approachPower = Math.min(1.0, approachPower + POWER_STEP);
            if (down && !lastDown) approachPower = Math.max(POWER_STEP, approachPower - POWER_STEP);
            lastUp = up; lastDown = down;
            telemetry.addLine("Fic Scoop Flower Test: A run, X unjam on/off, B abort");
            telemetry.addData("pala (dpad left/right)", dual ? "B, two servos" : "A, one servo");
            telemetry.addData("approach power (dpad up/down)", "%.2f", approachPower);
            telemetry.update();
        }
        if (isStopRequested()) return;
        FicBotContainer robot = new FicBotContainer(hardwareMap, dual);
        ElapsedTime clock = new ElapsedTime();
        try {
            clock.reset();
            boolean lastA = false, lastX = false, lastY = false;
            int runs = 0;
            while (opModeIsActive()) {
                robot.periodic();
                boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;
                if (x && !lastX) unjam = !unjam;
                if (y && !lastY) collect = !collect;
                lastY = y;
                if (a && !lastA) runOnce(robot, clock, ++runs);
                lastA = a; lastX = x;
                show(clock, "idle", runs);
            }
        } finally {
            robot.stopAll();
        }
    }

    private void runOnce(FicBotContainer robot, ElapsedTime clock, int n) {
        robot.intake.intakeIn();
        robot.scoop.deploy();
        if (!phase(robot, clock, n, "deploy", dual ? DEPLOY_DUAL_S : DEPLOY_S, 0.0)) return;
        if (!phase(robot, clock, n, "approach", START_GAP_M / APPROACH_MPS + APPROACH_EXTRA_S, approachPower)) return;
        if (!phase(robot, clock, n, "push", PUSH_S, PUSH_POWER)) return;
        for (int k = 0; unjam && k < UNJAM_TIMES; k++) {
            if (!phase(robot, clock, n, "unjam back", UNJAM_BACK_M / APPROACH_MPS, -approachPower)) return;
            if (!phase(robot, clock, n, "unjam in", UNJAM_BACK_M / APPROACH_MPS + APPROACH_EXTRA_S / 2, approachPower)) return;
            if (!phase(robot, clock, n, "push", PUSH_S / 2, PUSH_POWER)) return;
        }
        if (!phase(robot, clock, n, "back out", (dual ? STOW_BACK_DUAL_M : STOW_BACK_M) / APPROACH_MPS,
                -Math.max(approachPower, APPROACH_POWER))) return;
        robot.drivetrain.stop();
        robot.scoop.stow();
        if (collect) {
            // the pala is up and the intake free: drive in again to pick up what came out and stayed in front
            if (!phase(robot, clock, n, "stow", dual ? DEPLOY_DUAL_S : DEPLOY_S, 0.0)) return;
            if (!phase(robot, clock, n, "collect", (dual ? STOW_BACK_DUAL_M : STOW_BACK_M) / APPROACH_MPS + COLLECT_EXTRA_S,
                    Math.max(approachPower, APPROACH_POWER))) return;
        }
        phase(robot, clock, n, "tail", TAIL_S, 0.0);
        robot.intake.stop();
        robot.drivetrain.stop();
    }

    /** Drive straight at forward power for s seconds; false if aborted (B) or the OpMode ends. */
    private boolean phase(FicBotContainer robot, ElapsedTime clock, int n, String name, double s, double forward) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < s) {
            if (gamepad1.b) {
                robot.drivetrain.stop();
                robot.scoop.stow();
                robot.intake.stop();
                return false;
            }
            robot.drivetrain.driveRobotCentric(forward, 0.0, 0.0);
            robot.periodic();
            show(clock, name, n);
        }
        return opModeIsActive();
    }

    private void show(ElapsedTime clock, String state, int runs) {
        telemetry.addData("state", state);
        telemetry.addData("t", "%.2f", clock.seconds());
        telemetry.addData("pala", dual ? "B" : "A");
        telemetry.addData("unjam", unjam ? "on" : "off");
        telemetry.addData("collect", collect ? "on" : "off");
        telemetry.addData("approach power", "%.2f", approachPower);
        telemetry.addData("runs", "%d", runs);
        telemetry.update();
    }
}
