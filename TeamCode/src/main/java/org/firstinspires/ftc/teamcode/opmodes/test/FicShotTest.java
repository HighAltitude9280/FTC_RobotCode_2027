package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.fic.BurstPacer;
import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.util.HubLed;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * Fic Bot burst test: the robot stays where it was placed (aimed at the raised CELL), the flywheel runs at a target
 * RPM the driver sets, and A fires one burst with AutoShoot's own timing and feed ({@link FicAutoShoot#SETTLE_S},
 * {@link FicAutoShoot#FEED_S}, {@link FicAutoShoot#PREFEED_POWER}): wait for the RPM to settle, open the gate and
 * feed, close. Used to time the burst on the robot (Kanban 3.4 and 4.4: under 1 s from the gate order to the 4th
 * ball) and in the twin.
 *
 * <p>Gamepad 1 after START: dpad up/down = target RPM +-{@link #STEP_RPM}; right/left bumper = +-{@link #BIG_STEP_RPM};
 * A = burst; B = flywheel off.
 *
 * <p>Traceability: every loop goes to a {@link RunLog} (its file name is on the telemetry; one file per run, with the
 * APK's commit and every gain and gate position in its header, and a "burst" event row with the live values at each
 * gate order). The hubs' LEDs turn {@link HubLed#MARK} at the gate order, to line the video up with the log.
 */
@TeleOp(name = "Fic Shot Test", group = "Fic")
public class FicShotTest extends LinearOpMode {
    public static final double DEFAULT_RPM = 2000.0;
    public static final double STEP_RPM = 10.0, BIG_STEP_RPM = 100.0;
    /** Give up waiting for the RPM after this and do not fire (the burst is only timed from a settled flywheel). */
    public static final double SPINUP_MAX_S = 3.0;

    private FicBotContainer robot;
    private RunLog log;
    private final ElapsedTime clock = new ElapsedTime();
    private double intakePower = 0.0;
    private int bursts = 0;

    @Override
    public void runOpMode() {
        robot = new FicBotContainer(hardwareMap);
        log = RunLog.open("FicShotTest", "event", "state", "burst", "target_rpm", "rpm", "enc_pos", "power",
                "volts", "gate_open", "intake_power");
        header();
        HubLed.set(hardwareMap, HubLed.IDLE);
        telemetry.addLine("Fic Shot Test: dpad +-10 rpm, bumpers +-100, A burst, B flywheel off");
        telemetry.addData("log", log.fileName());
        telemetry.update();
        double rpm = DEFAULT_RPM;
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
                    burst(++bursts);
                }
                lastUp = up; lastDown = down; lastRb = rb; lastLb = lb; lastA = a; lastB = b;
                record("", "idle");
                show(robot.shooter.getTargetRPM(), "idle");
            }
        } finally {
            robot.stopAll();
            HubLed.set(hardwareMap, HubLed.IDLE);
            log.close();
        }
    }

    private void burst(int n) {
        ElapsedTime w = new ElapsedTime();
        double settled = -1;
        boolean ready = false;
        if (FicAutoShoot.PREFEED_POWER > 0.0) setIntake(FicAutoShoot.PREFEED_POWER);   // Kanban 3.4 lever, off by default
        while (opModeIsActive() && w.seconds() < SPINUP_MAX_S) {
            robot.periodic();
            if (robot.shooter.isAtTargetRPM()) {
                if (settled < 0) settled = w.seconds();
                if (w.seconds() - settled >= FicAutoShoot.SETTLE_S) { ready = true; break; }
            } else settled = -1;
            record("", "spinup");
            show(robot.shooter.getTargetRPM(), "spin-up");
        }
        if (!ready) {                                   // never time a burst from a flywheel that is not on speed
            setIntake(0.0);
            record("spinup_timeout", "spinup");
            telemetry.addData("burst", "%d NOT fired: rpm %.0f never settled at %.0f", n,
                    robot.shooter.getCurrentRPM(), robot.shooter.getTargetRPM());
            log.flush();
            return;
        }
        telemetry.addData("burst", "%d open at t=%.2f rpm=%.0f", n, clock.seconds(), robot.shooter.getCurrentRPM());
        robot.gate.open();
        setIntake(0.0);                                 // nothing loads the gate while it opens (FicAutoShoot.GATE_LEAD_S)
        HubLed.set(hardwareMap, HubLed.MARK);
        record("gate_open " + liveParams(), "feed");
        ElapsedTime f = new ElapsedTime();
        while (opModeIsActive() && f.seconds() < FicAutoShoot.GATE_LEAD_S) {   // the gate opens, the indexer waits
            robot.periodic();
            record("", "feed");
            show(robot.shooter.getTargetRPM(), "feed");
        }
        BurstPacer pacer = new BurstPacer();
        ElapsedTime p = new ElapsedTime();
        boolean feeding = false;
        record("push", "feed");
        while (opModeIsActive()) {
            robot.periodic();
            double t = p.seconds();
            int ballsBefore = pacer.balls();
            boolean push = pacer.update(t, robot.shooter.getRPMError());
            if (pacer.done(t)) break;
            if (push != feeding) {
                if (push) robot.intake.intakeIn(); else robot.intake.stop();
                intakePower = push ? FicBotConstants.IntakeIndexer.IN_POWER : 0.0;
                feeding = push;
            }
            String ev = pacer.balls() > ballsBefore ? "ball " + pacer.balls() : "";
            record(ev, push ? "feed" : "hold");
            show(robot.shooter.getTargetRPM(), push ? "feed" : "hold");
        }
        robot.gate.close();
        robot.intake.stop();
        intakePower = 0.0;
        HubLed.set(hardwareMap, HubLed.IDLE);
        record("gate_close", "idle");
        log.flush();                                    // the robot is idle now: a few ms of file writing cost nothing
    }

    private void setIntake(double power) {
        robot.hardware.intakeIndexer.setIntakeMotorPower(power);
        intakePower = power;
    }

    private void record(String event, String state) {
        log.row(event, state, bursts, robot.shooter.getTargetRPM(), robot.shooter.getCurrentRPM(),
                robot.hardware.shooter.getLeaderPosition(), robot.hardware.shooter.getAppliedPower(),
                robot.hardware.shooter.getBatteryVolts(), robot.gate.isOpen() ? 1 : 0, intakePower);
    }

    /** The values Panels can change, as they are at this instant (kept in the gate-order row of the log). */
    public static String liveParams() {
        return String.format(Locale.US, "kS=%.5f;kV=%.7f;kP=%.6f;kI=%.6f;kD=%.6f;gate_open=%.3f;gate_closed=%.3f;"
                        + "settle_s=%.3f;feed_s=%.3f;prefeed=%.2f;gate_lead_s=%.3f;pace_drop=%.0f;pace_resume=%.0f;"
                        + "burst_balls=%d;pace_tail_s=%.3f;pace_max_s=%.2f",
                FicBotConstants.Shooter.kS, FicBotConstants.Shooter.kV, FicBotConstants.Shooter.kP,
                FicBotConstants.Shooter.kI, FicBotConstants.Shooter.kD, FicBotConstants.Gate.OPEN_POSITION,
                FicBotConstants.Gate.CLOSED_POSITION, FicAutoShoot.SETTLE_S, FicAutoShoot.FEED_S,
                FicAutoShoot.PREFEED_POWER, FicAutoShoot.GATE_LEAD_S, FicAutoShoot.PACE_DROP_RPM,
                FicAutoShoot.PACE_RESUME_RPM, FicAutoShoot.BURST_BALLS, FicAutoShoot.PACE_TAIL_S,
                FicAutoShoot.PACE_MAX_S);
    }

    private void header() {
        log.header("params_at_start", liveParams())
                .header("rpm_tolerance", FicBotConstants.Shooter.RPM_TOLERANCE)
                .header("leader", FicBotConstants.Shooter.LEADER_NAME + ":" + FicBotConstants.Shooter.LEADER_DIRECTION)
                .header("follower", FicBotConstants.Shooter.FOLLOWER_NAME + ":" + FicBotConstants.Shooter.FOLLOWER_DIRECTION)
                .header("intake_in_power", FicBotConstants.IntakeIndexer.IN_POWER)
                .header("default_rpm", DEFAULT_RPM);
    }

    private void show(double target, String state) {
        telemetry.addData("state", state);
        telemetry.addData("t", "%.2f", clock.seconds());
        telemetry.addData("target rpm", "%.0f", target);
        telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
        telemetry.addData("bursts", "%d", bursts);
        telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
        telemetry.update();
    }
}
