package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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
 * itself once the wheel is on speed. Checks that the robot still shoots as before and that "at 2090 RPM the gate
 * opens" works on the robot.
 *
 * <p>Init: dpad left/right picks shooter2's direction (the code's, or the opposite) in case the two geared motors
 * fight; the telemetry says which one is in use. After START, gamepad 1:
 * <ul>
 *   <li>sticks: drive (robot centric, {@link #DRIVE_SCALE});</li>
 *   <li>right trigger held: shoot. Waits until the RPM is within tolerance for {@link FicAutoShoot#SETTLE_S}, then
 *       opens the gate and runs the intake; releasing it closes the gate;</li>
 *   <li>left/right bumper held: intake in (collect); X / Y: gate open / closed by hand;</li>
 *   <li>A: flywheel on/off (on at START); dpad up/down: target RPM +-10; B: everything off.</li>
 * </ul>
 * If the wheel stays under half its target at full power for {@link #FIGHT_S}, the flywheel is cut and the
 * telemetry says so (the motors are probably fighting: change shooter2's direction in init).
 *
 * <p>Traceability: a {@link RunLog} per run (APK commit and live gains in the header), a "gate_open" row with the live
 * values at every opening, and the hubs' LEDs at {@link HubLed#MARK} while the gate is open.
 */
@Configurable   // Panels: HOLD_RPM, DRIVE_SCALE
@TeleOp(name = "Fic Shooter Hold Test", group = "Fic")
public class FicShooterHoldTest extends LinearOpMode {
    /** The match shot RPM: the operator's near preset and the AUTO preload (twin, eta 0.5 [supuesto]). */
    public static double HOLD_RPM = FicOperatorProfile.NEAR_RPM;
    public static double DRIVE_SCALE = 0.65;                 // as the manual test
    public static final double STEP_RPM = 10.0;
    /** Full power for this long with the wheel under half its target: the motors are fighting, cut them. */
    public static final double FIGHT_S = 1.5;

    private enum Shot { OFF, WAITING, OPEN }

    private FicBotContainer robot;
    private RunLog log;
    private final ElapsedTime clock = new ElapsedTime();
    private double target = HOLD_RPM, inRangeSince = -1, openedAt = -1, fightSince = -1, lastShotS = -1;
    private double intakePower = 0.0;
    private boolean shooterOn = true, fighting = false, manualGate = false, ledMark = false;
    private int openings = 0;
    private Shot shot = Shot.OFF;
    private DcMotorSimple.Direction followerDirection = FicBotConstants.Shooter.FOLLOWER_DIRECTION;

    @Override
    public void runOpMode() {
        robot = new FicBotContainer(hardwareMap);
        DcMotorEx follower = hardwareMap.get(DcMotorEx.class, FicBotConstants.Shooter.FOLLOWER_NAME);
        log = RunLog.open("FicShooterHoldTest", "event", "shot", "openings", "target_rpm", "rpm", "enc_pos", "power",
                "volts", "gate_open", "intake_power");
        HubLed.set(hardwareMap, HubLed.IDLE);

        boolean lastLeft = false, lastRight = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left && !lastLeft) followerDirection = DcMotorSimple.Direction.FORWARD;
            if (gamepad1.dpad_right && !lastRight) followerDirection = DcMotorSimple.Direction.REVERSE;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
            telemetry.addLine("Fic Shooter Hold Test: RT dispara (abre sola al llegar a la rpm)");
            telemetry.addData("shooter2", "%s%s  (dpad izq = FORWARD, der = REVERSE)", followerDirection,
                    followerDirection == FicBotConstants.Shooter.FOLLOWER_DIRECTION ? " = codigo" : " != codigo");
            telemetry.addData("rpm objetivo", "%.0f", HOLD_RPM);
            telemetry.addData("log", log.fileName());
            telemetry.update();
        }
        follower.setDirection(followerDirection);
        log.header("params_at_start", FicShotTest.liveParams())
                .header("hold_rpm", HOLD_RPM)
                .header("rpm_tolerance", FicBotConstants.Shooter.RPM_TOLERANCE)
                .header("leader", FicBotConstants.Shooter.LEADER_NAME + ":" + FicBotConstants.Shooter.LEADER_DIRECTION)
                .header("follower", FicBotConstants.Shooter.FOLLOWER_NAME + ":" + followerDirection);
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

                // Shooting: RT held -> wait for the RPM, open, feed; released -> close
                boolean rt = gamepad1.right_trigger > 0.2 && !gamepad1.b;
                if (rt) {
                    if (shot == Shot.OFF) shot = Shot.WAITING;
                    if (shot == Shot.WAITING && inRangeSince >= 0 && now - inRangeSince >= FicAutoShoot.SETTLE_S) {
                        shot = Shot.OPEN;
                        openedAt = now;
                        openings++;
                        manualGate = false;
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

                // Gate by hand (only when not shooting)
                if (shot == Shot.OFF) {
                    if (gamepad1.x && !robot.gate.isOpen()) { robot.gate.open(); manualGate = true; event = "gate_open_manual"; }
                    if ((gamepad1.y || gamepad1.b) && robot.gate.isOpen()) { robot.gate.close(); manualGate = false; event = "gate_close_manual"; }
                }

                // Intake: feeding while the gate is open for a shot, collecting with the bumpers
                boolean collect = gamepad1.left_bumper || gamepad1.right_bumper;
                double want = gamepad1.b ? 0.0 : (shot == Shot.OPEN || collect) ? FicBotConstants.IntakeIndexer.IN_POWER : 0.0;
                if (want != intakePower) {
                    if (want > 0) robot.intake.intakeIn(); else robot.intake.stop();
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
        String state = fighting ? "SHOOTER CORTADO: los motores pelean, cambia shooter2 en init"
                : robot.shooter.getTargetRPM() <= 0 ? "SHOOTER APAGADO (A lo prende)"
                : shot == Shot.OPEN ? String.format("TIRANDO: compuerta abierta hace %.2f s", now - openedAt)
                : shot == Shot.WAITING ? "ESPERANDO RPM para abrir"
                : inRange ? "LISTO para tirar (RT)" : "SUBIENDO";
        telemetry.addData("estado", state);
        telemetry.addData("rpm", "%.0f / %.0f  (error %+.0f, tolerancia +-%.0f)", rpm, robot.shooter.getTargetRPM(),
                rpm - robot.shooter.getTargetRPM(), FicBotConstants.Shooter.RPM_TOLERANCE);
        telemetry.addData("en rango", inRange ? String.format("si, hace %.2f s", now - inRangeSince) : "no");
        telemetry.addData("potencia shooter", "%.2f", robot.hardware.shooter.getAppliedPower());
        telemetry.addData("bateria", "%.2f V", robot.hardware.shooter.getBatteryVolts());
        telemetry.addData("compuerta", robot.gate.isOpen() ? (manualGate ? "ABIERTA (a mano)" : "ABIERTA") : "cerrada");
        telemetry.addData("intake", "%.2f", intakePower);
        telemetry.addData("tiros", "%d  (ultimo: compuerta abierta %.2f s)", openings, lastShotS);
        telemetry.addData("shooter2", followerDirection.toString());
        telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
        telemetry.update();
    }
}
