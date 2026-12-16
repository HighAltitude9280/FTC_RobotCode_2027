package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.controllerProfiles.FicOperatorProfile;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.util.HubLed;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Manual shooting test with the match flywheel: like a manual test (drive, collect, gate by hand), but the flywheel
 * runs the real velocity loop (FicBotContainer's shooter) at the match shot RPM the whole time, and the gate opens by
 * itself (RT held) once the wheel is on speed. Checks that the robot still shoots as before and that "at 2090 RPM the gate
 * opens" works on the robot.
 *
 * <p>Motor directions: FicBotConstants, as Tupu checked them on the robot (16-dic). After START, gamepad 1:
 * <ul>
 *   <li>sticks: drive (robot centric, {@link #DRIVE_SCALE});</li>
 *   <li>LB/RB held: collect with the gate closed, indexer at {@link #COLLECT_VOLTS};</li>
 *   <li>RT held: shoot. The gate opens once the RPM has been within tolerance for {@link FicAutoShoot#SETTLE_S} and
 *       stays open while RT is held, indexer at {@link #FEED_VOLTS}; releasing RT closes it;</li>
 *   <li>A: flywheel on/off (on at START); dpad up/down: target RPM +-10; B: everything off.</li>
 * </ul>
 * If the wheel stays under half its target at full power for {@link #FIGHT_S}, the flywheel is cut and the
 * telemetry says so.
 *
 * <p>Traceability: a {@link RunLog} per run (APK commit and live gains in the header), a "gate_open" row with the live
 * values at every opening, and the hubs' LEDs at {@link HubLed#MARK} while the gate is open.
 */
@Configurable   // Panels: HOLD_RPM, DRIVE_SCALE, FEED_VOLTS, COLLECT_VOLTS
@TeleOp(name = "Fic Shooter Hold Test", group = "Fic")
public class FicShooterHoldTest extends LinearOpMode {
    /** The match shot RPM: the operator's near preset and the AUTO preload (twin, eta 0.5 [supuesto]). */
    public static double HOLD_RPM = FicOperatorProfile.NEAR_RPM;
    public static double DRIVE_SCALE = 0.65;                 // as the manual test
    public static final double STEP_RPM = 10.0;
    /** Full power for this long with the wheel under half its target: something is wrong, cut the flywheel. */
    public static final double FIGHT_S = 1.5;
    /** Indexer voltage while the gate is open (shooting); battery compensated, 12 V = the motor's rated voltage. */
    public static double FEED_VOLTS = 12.0;
    /** Indexer voltage while collecting against the closed gate [supuesto: tune in Panels]. */
    public static double COLLECT_VOLTS = 8.0;

    private enum Shot { OFF, WAITING, OPEN }

    private FicBotContainer robot;
    private RunLog log;
    private final ElapsedTime clock = new ElapsedTime();
    private double target = HOLD_RPM, inRangeSince = -1, openedAt = -1, fightSince = -1, lastShotS = -1;
    private double intakePower = 0.0;
    private boolean shooterOn = true, fighting = false, ledMark = false;
    private int openings = 0;
    private Shot shot = Shot.OFF;

    @Override
    public void runOpMode() {
        robot = new FicBotContainer(hardwareMap);
        log = RunLog.open("FicShooterHoldTest", "event", "shot", "openings", "target_rpm", "rpm", "enc_pos", "power",
                "volts", "gate_open", "intake_power");
        HubLed.set(hardwareMap, HubLed.IDLE);

        telemetry.addLine("Fic Shooter Hold Test: LB/RB recoge, RT tira (abre al llegar a 2090)");
        telemetry.addData("rpm objetivo", "%.0f", HOLD_RPM);
        telemetry.addData("log", log.fileName());
        telemetry.update();
        waitForStart();
        log.header("params_at_start", FicShotTest.liveParams())
                .header("hold_rpm", HOLD_RPM)
                .header("rpm_tolerance", FicBotConstants.Shooter.RPM_TOLERANCE)
                .header("leader", FicBotConstants.Shooter.LEADER_NAME + ":" + FicBotConstants.Shooter.LEADER_DIRECTION)
                .header("follower", FicBotConstants.Shooter.FOLLOWER_NAME + ":" + FicBotConstants.Shooter.FOLLOWER_DIRECTION);
        if (isStopRequested()) { log.close(); return; }

        clock.reset();
        target = HOLD_RPM;
        robot.shooter.setTargetRPM(target);
        boolean lastA = false, lastUp = false, lastDown = false;
        try {
            while (opModeIsActive()) {
                robot.periodic();
                double now = clock.seconds();
                String event = "";

                // Drive
                double y = -gamepad1.left_stick_y, x = gamepad1.left_stick_x, r = gamepad1.right_stick_x;
                double s = gamepad1.b ? 0.0 : DRIVE_SCALE;
                robot.drivetrain.driveRobotCentric(y * s, x * s, r * s);

                // Flywheel: on at the shot RPM unless A/B turned it off or the motors fight
                if (gamepad1.a && !lastA) shooterOn = !shooterOn;
                if (gamepad1.b) shooterOn = false;
                if (gamepad1.dpad_up && !lastUp) target += STEP_RPM;
                if (gamepad1.dpad_down && !lastDown) target = Math.max(0.0, target - STEP_RPM);
                lastA = gamepad1.a; lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
                if (shooterOn && !fighting) {
                    if (robot.shooter.getTargetRPM() != target) robot.shooter.setTargetRPM(target);
                } else if (robot.shooter.getTargetRPM() != 0.0) {
                    robot.shooter.stop();
                }
                double rpm = robot.shooter.getCurrentRPM();
                if (robot.shooter.getTargetRPM() > 0 && robot.hardware.shooter.getAppliedPower() >= 0.95
                        && rpm < 0.5 * robot.shooter.getTargetRPM()) {
                    if (fightSince < 0) fightSince = now;
                    if (now - fightSince >= FIGHT_S && !fighting) {
                        fighting = true;
                        robot.shooter.stop();
                        event = "fight_cut";
                    }
                } else fightSince = -1;

                boolean inRange = robot.shooter.getTargetRPM() > 0 && robot.shooter.isAtTargetRPM();
                if (inRange) { if (inRangeSince < 0) inRangeSince = now; } else inRangeSince = -1;

                // Shooting: RT held -> the gate opens once the wheel is on target and stays open while RT is held
                // (a ball's dip does not shut it); released -> closes. The indexer feeds at FEED_VOLTS while open.
                boolean rt = gamepad1.right_trigger > 0.2 && !gamepad1.b;
                boolean onTarget = inRangeSince >= 0 && now - inRangeSince >= FicAutoShoot.SETTLE_S;
                if (rt) {
                    if (shot == Shot.OFF) shot = Shot.WAITING;
                    if (shot == Shot.WAITING && onTarget) {
                        shot = Shot.OPEN;
                        openedAt = now;
                        openings++;
                        robot.gate.open();
                        event = "gate_open " + FicShotTest.liveParams();
                    }
                } else if (shot != Shot.OFF) {
                    if (shot == Shot.OPEN) {
                        robot.gate.close();
                        lastShotS = now - openedAt;
                        event = "gate_close";
                    }
                    shot = Shot.OFF;
                }

                // Indexer: feeding while the gate is open (FEED_VOLTS); LB/RB collect against the closed gate
                // (COLLECT_VOLTS, lower so the stack does not push the gate's horn off its spline)
                boolean collect = gamepad1.left_bumper || gamepad1.right_bumper;
                double volts = gamepad1.b ? 0.0 : shot == Shot.OPEN ? FEED_VOLTS : collect ? COLLECT_VOLTS : 0.0;
                double battery = robot.hardware.shooter.getBatteryVolts();
                double want = volts <= 0.0 ? 0.0 : Math.min(1.0, volts / (battery > 1.0 ? battery : 12.0));
                if (Math.abs(want - intakePower) > 0.01 || (want == 0.0 && intakePower != 0.0)) {
                    robot.hardware.intakeIndexer.setIntakeMotorPower(want);
                    intakePower = want;
                }

                if (robot.gate.isOpen() != ledMark) {            // only on a change: each call is a hub command
                    ledMark = robot.gate.isOpen();
                    HubLed.set(hardwareMap, ledMark ? HubLed.MARK : HubLed.IDLE);
                }
                log.row(event, shot, openings, robot.shooter.getTargetRPM(), rpm,
                        robot.hardware.shooter.getLeaderPosition(), robot.hardware.shooter.getAppliedPower(),
                        robot.hardware.shooter.getBatteryVolts(), robot.gate.isOpen() ? 1 : 0, intakePower);
                if (event.equals("gate_close")) log.flush();
                show(now, rpm, inRange);
            }
        } finally {
            robot.stopAll();
            HubLed.set(hardwareMap, HubLed.IDLE);
            log.close();
        }
    }

    private void show(double now, double rpm, boolean inRange) {
        String state = fighting ? "SHOOTER CORTADO: a toda potencia no pasa de la mitad de la rpm"
                : robot.shooter.getTargetRPM() <= 0 ? "SHOOTER APAGADO (A lo prende)"
                : shot == Shot.OPEN ? String.format("TIRANDO: compuerta abierta hace %.2f s", now - openedAt)
                : shot == Shot.WAITING ? "RT: esperando la rpm para abrir"
                : inRange ? "LISTO: RT para tirar, LB/RB para recoger" : "SUBIENDO";
        telemetry.addData("estado", state);
        telemetry.addData("rpm", "%.0f / %.0f  (error %+.0f, tolerancia +-%.0f)", rpm, robot.shooter.getTargetRPM(),
                rpm - robot.shooter.getTargetRPM(), FicBotConstants.Shooter.RPM_TOLERANCE);
        telemetry.addData("en rango", inRange ? String.format("si, hace %.2f s", now - inRangeSince) : "no");
        telemetry.addData("potencia shooter", "%.2f", robot.hardware.shooter.getAppliedPower());
        telemetry.addData("bateria", "%.2f V", robot.hardware.shooter.getBatteryVolts());
        telemetry.addData("compuerta", robot.gate.isOpen() ? "ABIERTA" : "cerrada");
        telemetry.addData("indexer", "%.2f de potencia (recoger %.1f V, tirar %.1f V)", intakePower, COLLECT_VOLTS, FEED_VOLTS);
        telemetry.addData("aperturas", "%d  (ultima: abierta %.2f s)", openings, lastShotS);
        telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
        telemetry.update();
    }
}
