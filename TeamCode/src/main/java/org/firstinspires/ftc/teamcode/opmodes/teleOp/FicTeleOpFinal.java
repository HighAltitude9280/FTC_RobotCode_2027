package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.opmodes.auto.FicThreeTipAuto;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commands.fic.BurstPacer;
import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.FicImuLocalizer;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.robot.FicHeadingHandoff;
import org.firstinspires.ftc.teamcode.subsystems.scoop.ServoScoopIO;
import org.firstinspires.ftc.teamcode.util.FicCurrentMonitor;
import org.firstinspires.ftc.teamcode.util.FicHeadingPid;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Fic Bot's match TeleOp, one OpMode per alliance ({@link FicTeleOpFinalRed}, {@link FicTeleOpFinalBlue}).
 *
 * <p>Driver (gamepad 1):
 * <ul>
 *   <li>Sticks: field-centric from AUTO all match (left = move, right X = turn). Options re-centres. Share/Back
 *       toggles robot-centric (and back). RB slows the drive.</li>
 *   <li>RT held: only the shooter, the indexer and the gate (the sticks keep driving): pulse the indexer in reverse,
 *       then spin up and open the gate on speed. Releasing RT closes the gate and turns the shooter and indexer off.
 *       Feed continuously while held, from FicAutoShoot.GATE_LEAD_S after the gate opens. One vibration after the nominal burst duration cues release.</li>
 *   <li>LT held: the left stick still drives (no position hold); the robot aims with the Limelight at our alliance's CELL in the robot's half of the
 *       field (audience half: the CELL by our drivers' wall's side, SHOOT_FIRST's; far half: SHOOT_SECOND's), from the
 *       AUTO's pose carried by odometry. Without an AUTO pose it aims at the raised CELL. Then one paced burst.
 *       After one second without usable tags, aim with the press heading from odometry. One vibration on completion.</li>
 *   <li>Release the active trigger to close the gate and restore manual drive and the operator's intake mode.
 *       Release both triggers before starting another shot. RT wins a simultaneous initial press.</li>
 * </ul>
 *
 * <p>Operator (gamepad 2):
 * <ul>
 *   <li>Pala fully manual: LB held lowers it, RB held raises it (SCOOP_RATE), from STOWED on the first press, within
 *       STOWED/DEPLOYED +- SCOOP_MARGIN; nothing moves it at INIT or START.
 *       A selects intake; Y selects outtake.</li>
 *   <li>X closes the gate, cancels a shot and turns the intake and flywheel off. The next shot re-enables idle RPM.</li>
 *   <li>B toggles the gate outside a shot. D-pad left pulses outtake outside a shot.</li>
 *   <li>D-pad up/down adjusts the shot RPM by 20 for this match; D-pad right puts it back to SHOOT_RPM.</li>
 *   <li>Share + D-pad up/down shifts both gate positions by 0.01 for this match. Check both positions in the pit.</li>
 * </ul>
 */
@Configurable
public abstract class FicTeleOpFinal extends LinearOpMode {
    public static double SHOOT_RPM = 2160.0;
    /** Operator LT/RT held: both pala positions move at this rate (position units per second). */
    public static double SCOOP_RATE = 0.4;
    /** LT: fire anyway this long after the press when the aim has not settled (Tupu, 19-dec). */
    public static double LT_MAX_ALIGN_S = 2.0;
    /** LT with no tags and no AUTO pose: turn to this driver-frame heading (degrees, the "driver heading" telemetry,
     *  re-centred by Options). Off until measured in the pit: aim the robot by hand, read it, set it here. */
    public static boolean USE_DRIVER_AIM = false;
    /** LT held across the field's middle: switch CELL once this far (inches) past it. */
    public static double CELL_SWITCH_IN = 6.0;
    /** Camera snapshots on LT presses (1st and every 5th), for the exposure. */
    public static boolean SNAPSHOTS = true;
    /** How far past STOWED (up) and DEPLOYED (down) the manual pala may go, for a servo that is a bit off. */
    public static double SCOOP_MARGIN = 0.05;
    public static double DRIVER_AIM_DEG_RED = 0.0, DRIVER_AIM_DEG_BLUE = 0.0;
    /** CELL mouths (Pedro inches, red frame; blue = point reflection). LT turns the shooter (the robot's back) onto the
     *  quadrant's CELL with odometry until the Limelight sees its tags [inferido from the AUTO's shot poses:
     *  SHOOT_FIRST and SHOOT_SECOND face these within 7 deg; the camera refines]. */
    public static double CELL_X = 57.8, CELL_A_Y = 91.7, CELL_B_Y = 49.5;
    public static double IDLE_RPM = 1000.0;
    public static double SHOOT_INTAKE_POWER = 0.8;
    public static double INTAKE_POWER = FicBotConstants.IntakeIndexer.IN_POWER;
    public static double OUTTAKE_POWER = FicBotConstants.IntakeIndexer.OUT_POWER;
    public static double PULSE_SECONDS = 0.15; // Assumed until the pit measures the release pulse.
    public static double PULSE_POWER = FicBotConstants.IntakeIndexer.OUT_POWER;
    public static double PRECISION_SCALE = 0.4;
    public static double TRIGGER_THRESHOLD = 0.2;
    public static double HOLD_POSITION_KP = 0.085, HOLD_POSITION_KD = 0.008; // Power per inch, per inch/s.
    public static double HOLD_HEADING_KP = 2.5, HOLD_HEADING_KD = 0.16; // Power per radian, per rad/s.
    public static double HOLD_MAX_POWER = 0.45;

    private enum IntakeMode { OFF, IN, OUT }
    private enum Shot { NONE, RT, LT }
    private enum Phase { ALIGN, SPIN_UP, PULSE, READY, GATE_LEAD, FIRING, DONE, CANCELLED }

    private final ElapsedTime clock = new ElapsedTime();
    private FicBotContainer robot;
    private FicImuLocalizer odometry;
    private Servo gateServo;
    private RunLog log;
    private FicCurrentMonitor amps;
    private FicTeleOpAim vision;
    private IntakeMode intakeMode = IntakeMode.OFF;
    private Shot shot = Shot.NONE;
    private Phase phase = Phase.DONE;
    private Pose pressPose;
    private BurstPacer pacer;
    private double holdHeading, shotStart, phaseStart, settledSince, alignedSince, manualPulseUntil;
    private double lastGateCommand = Double.NaN;
    private boolean sawAim, gateOpen, idleEnabled = true, armed = true, rumbleSent;
    private boolean frameBlue;
    private String aimSource = "-";
    private double aimTarget = Double.NaN, lastTagError = Double.NaN;
    private final FicHeadingPid headingPid = new FicHeadingPid();
    private RunLog aimLog;
    private boolean robotCentric = false;
    private int rpmOffset, gateSteps;
    private double scoopPos = Double.NaN, lastOperatorT = -1, lastScoopBeat = -1;
    private RunLog scoopLog, camLog;
    private int ltPresses;
    private double lastFrameMs = Double.NaN;
    private Servo scoopServo;
    private double lastScoopCommand = Double.NaN;
    private boolean poseKnown;
    private final boolean[] held = new boolean[13];
    private FicAutoShoot.Cell ltCell = FicAutoShoot.Cell.AUTO;
    private String cellText = "-";

    /** The alliance picked on the Driver Station (which OpMode). */
    protected abstract boolean blue();

    @Override
    public void runOpMode() {
        // Fully manual pala (Tupu, 19-dec): the container must not stow it at INIT; the TeleOp writes it only on LB/RB.
        robot = new FicBotContainer(hardwareMap, false, false);
        amps = new FicCurrentMonitor(hardwareMap, "FicTeleOpFinal");
        odometry = new FicImuLocalizer(hardwareMap);
        gateServo = hardwareMap.get(Servo.class, FicBotConstants.Gate.SERVO_NAME);
        scoopServo = hardwareMap.get(Servo.class, FicBotConstants.Scoop.SERVO_NAME);

        double[] autoPose = FicHeadingHandoff.pose();
        if (autoPose != null) {
            odometry.setPose(new Pose(autoPose[0], autoPose[1], autoPose[2]));
            poseKnown = true;
        }
        double offset = FicHeadingHandoff.takeOffset();
        frameBlue = blue();
        String headingFrom = "INIT (Options re-centres)";
        if (!Double.isNaN(offset)) {
            robot.drivetrain.setFieldOffsetRadians(offset);
            headingFrom = String.format("AUTO %s (%.0f deg)", frameBlue ? "BLUE" : "RED", Math.toDegrees(offset));
        }

        telemetry.addLine("Fic TeleOp Final " + (blue() ? "BLUE" : "RED") + " (Dios Plan 67 Pancracio)");
        telemetry.addData("LT cell from", poseKnown ? "AUTO pose (quadrant)" : "no AUTO pose: raised CELL");
        telemetry.addData("heading from", headingFrom);
        telemetry.update();

        log = RunLog.open("FicTeleOpFinal", "event", "mode", "shot_s", "heading_deg", "target_rpm");
        scoopLog = RunLog.open("FicTeleOpFinalScoop", "event", "position", "lb", "rb", "lt", "rt");
        scoopLog.row("init", fmt(ServoScoopIO.lastCommanded), false, false, "", "");
        camLog = RunLog.open("FicTeleOpFinalCam", "shot", "connected", "valid", "pipeline", "n_tags", "tag_ids",
                "tag_area_pct", "tx_deg", "ty_deg", "staleness_ms", "capture_ms", "targeting_ms");
        aimLog = RunLog.open("FicTeleOpFinalAim", "phase", "source", "new_frame", "ll_connected", "tags", "tag_err_deg",
                "target_deg", "heading_deg", "error_deg", "turn");
        try {
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                robot.periodic();
                odometry.update();
                // Share/Back (the other side from Options) is the only way to robot-centric and back (Tupu, 19-dec).
                if (pressed(11, gamepad1.share || gamepad1.back)) robotCentric = !robotCentric;
                if (pressed(0, gamepad1.options)) {
                    robot.drivetrain.resetYaw();
                    odometry.rebaseYaw();
                } else {
                    FicHeadingHandoff.saveDriverFrame(robot.drivetrain.getFieldHeadingRadians(), frameBlue);
                    if (poseKnown) {   // a re-INIT keeps the field position too
                        Pose p = odometry.pose();
                        double h = FicHeadingHandoff.pose()[2];
                        FicHeadingHandoff.save(p.x(), p.y(), h, frameBlue);
                    }
                }

                double now = clock.seconds();
                boolean rt = gamepad1.right_trigger > TRIGGER_THRESHOLD;
                boolean lt = gamepad1.left_trigger > TRIGGER_THRESHOLD;
                if (shot != Shot.NONE && !(shot == Shot.RT ? rt : lt)) {
                    gateOpen = false;
                    if (shot == Shot.RT) {   // releasing RT turns the shooter and the indexer off (Tupu, 19-dec)
                        idleEnabled = false;
                        intakeMode = IntakeMode.OFF;
                        manualPulseUntil = 0;
                        record("rt_release", now);
                    }
                    shot = Shot.NONE;
                }
                if (!rt && !lt) armed = true;
                if (armed && (rt || lt)) startShot(rt ? Shot.RT : Shot.LT, now);

                readOperator(now);

                double intakePower;
                if (shot == Shot.NONE) {
                    double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                    drive(-gamepad1.left_stick_y * scale,
                            gamepad1.left_stick_x * scale, gamepad1.right_stick_x * scale);
                    robot.shooter.setTargetRPM(idleEnabled ? IDLE_RPM : 0);
                    intakePower = now < manualPulseUntil ? PULSE_POWER : operatorIntake();
                } else {
                    // Only LT looks for the target and holds the aimed heading; RT never turns the robot (Tupu, 19-dec:
                    // the press-heading hold spun it on the field).
                    // Only RT holds the position (Tupu, 19-dec): with LT the driver keeps moving with the left stick
                    // while the aim owns the heading, whatever the flywheel is doing.
                    // RT only runs the shooter, the indexer and the gate (Tupu, 19-dec): the driver keeps the chassis.
                    if (shot == Shot.RT) {
                        double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                        drive(-gamepad1.left_stick_y * scale, gamepad1.left_stick_x * scale, gamepad1.right_stick_x * scale);
                    } else {
                        double turn = ltTurn(now);
                        double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                        drive(-gamepad1.left_stick_y * scale, gamepad1.left_stick_x * scale,
                                turn);
                    }
                    intakePower = updateShot(now);
                }

                writeGate();
                writeScoop();
                logCamera(now);
                robot.intake.setPower(intakePower);
                telemetry.addData("shoot", shot == Shot.NONE ? "-" : phase.toString().replace('_', '-'));
                telemetry.addData("rpm", "%.0f / %.0f", robot.shooter.getCurrentRPM(), robot.shooter.getTargetRPM());
                telemetry.addData("gate", gateOpen ? "OPEN" : "closed");
                telemetry.addData("intake", "%s %.2f", intakeMode, intakePower);
                telemetry.addData("precision", gamepad1.right_bumper);
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                telemetry.addData("heading from", headingFrom);
                telemetry.addData("shot RPM", "%.0f (%+d)", shotRpm(), rpmOffset);
                telemetry.addData("gate offset", "%+.3f", gateSteps * 0.01);
                double mid = (FicBotConstants.Scoop.STOWED_POSITION + FicBotConstants.Scoop.DEPLOYED_POSITION) / 2;
                telemetry.addData("scoop", Double.isNaN(lastScoopCommand) ? "untouched" : lastScoopCommand > mid ? "DOWN" : "up");
                telemetry.addData("pala (op LB down, RB up)", "%.3f (last sent by any OpMode %.3f)", lastScoopCommand, ServoScoopIO.lastCommanded);
                telemetry.addData("drive", robotCentric ? "ROBOT-CENTRIC (Share/Back = field)" : "field-centric");
                telemetry.addData("aim", aimSource);
                telemetry.addData("aim target / error", "%.1f / %.1f deg", Math.toDegrees(aimTarget), headingPid.lastErrorDeg());
                telemetry.addData("ll", "%s tags %s tag err %.1f", robot.limelight.isConnected() ? "on" : "OFF",
                        java.util.Arrays.toString(robot.limelight.visibleTagIds()), lastTagError);
                telemetry.addData("driver heading", "%.1f deg", Math.toDegrees(robot.drivetrain.getFieldHeadingRadians()));
                telemetry.addData("LT cell", cellText);
                telemetry.addData("log", log.error() == null ? log.fileName() : log.error());
                amps.update();
                amps.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            robot.stopAll();
            gateOpen = false;
            lastGateCommand = Double.NaN;
            writeGate();
            log.close();
            amps.close();
            aimLog.close();
            scoopLog.close();
            camLog.close();
        }
    }

    private void readOperator(double now) {
        if (pressed(3, gamepad2.a)) intakeMode = IntakeMode.IN;
        if (pressed(4, gamepad2.y)) intakeMode = IntakeMode.OUT;
        boolean up = pressed(5, gamepad2.dpad_up);
        boolean down = pressed(6, gamepad2.dpad_down);
        int step = (up ? 1 : 0) - (down ? 1 : 0);
        if (gamepad2.share) {
            // Allow one endpoint to clip at the servo limit while keeping useful travel for the other.
            gateSteps = (int) Range.clip(gateSteps + step, -10, 10);
        } else {
            rpmOffset += 20 * step;
        }
        // Fully manual pala (Tupu, 19-dec): only LB (lower) and RB (raise), held, at SCOOP_RATE; the triggers do not
        // touch it. Nothing moves it at INIT or START. The first press starts from STOWED, never from what an earlier
        // OpMode left: the SDK floats the servos when an OpMode stops (LynxServoController.floatHardware -> pwmDisable),
        // so the pala may have dropped or been moved by hand since, and resuming an AUTO's DEPLOYED drove it to the
        // floor on one RB press (27a0e95, robot). It stays within STOWED - SCOOP_MARGIN .. DEPLOYED + SCOOP_MARGIN: below
        // that, RB turned it past up and over the top onto the robot, where the servo stalls.
        double dt = lastOperatorT < 0 ? 0 : Math.min(0.1, now - lastOperatorT);
        lastOperatorT = now;
        boolean lower = gamepad2.left_bumper, raise = gamepad2.right_bumper;
        if (lower != raise) {
            if (Double.isNaN(scoopPos)) {
                scoopPos = FicBotConstants.Scoop.STOWED_POSITION;
                scoopLog.row("start_from", fmt(scoopPos), lower, raise, fmt(gamepad2.left_trigger), fmt(gamepad2.right_trigger));
            }
            double stowed = FicBotConstants.Scoop.STOWED_POSITION, deployed = FicBotConstants.Scoop.DEPLOYED_POSITION;
            scoopPos = Range.clip(scoopPos + (lower ? 1 : -1) * SCOOP_RATE * dt,
                    Math.max(0, Math.min(stowed, deployed) - SCOOP_MARGIN), Math.min(1, Math.max(stowed, deployed) + SCOOP_MARGIN));
        }
        if (now - lastScoopBeat >= 0.5) {   // twice a second: proves nothing else moved it, and shows the buttons
            lastScoopBeat = now;
            scoopLog.row("beat", fmt(lastScoopCommand), lower, raise, fmt(gamepad2.left_trigger), fmt(gamepad2.right_trigger));
        }
        if (pressed(7, gamepad2.dpad_right)) rpmOffset = 0;   // back to SHOOT_RPM (Tupu, 19-dec)

        boolean toggleGate = pressed(8, gamepad2.b);
        boolean pulse = pressed(9, gamepad2.dpad_left);
        if (shot == Shot.NONE) {
            if (toggleGate) gateOpen = !gateOpen;
            if (pulse) manualPulseUntil = now + PULSE_SECONDS;
        }
        if (pressed(10, gamepad2.x)) {
            intakeMode = IntakeMode.OFF;
            idleEnabled = false;
            manualPulseUntil = 0;
            gateOpen = false;
            if (shot != Shot.NONE) phase = Phase.CANCELLED;
            robot.shooter.stop();
        }
    }

    private void startShot(Shot next, double now) {
        shot = next;
        armed = false;
        gateOpen = false;
        idleEnabled = true;
        rumbleSent = false;
        manualPulseUntil = 0;
        pressPose = odometry.pose();
        holdHeading = pressPose.heading();
        shotStart = now;
        settledSince = alignedSince = -1;
        sawAim = false;
        aimSource = shot == Shot.LT ? "SEARCHING" : "ODOMETRY (RT)";
        if (shot == Shot.LT) {
            ltCell = quadrantCell();
            vision = new FicTeleOpAim(robot.limelight, frameBlue, ltCell);
            aimTarget = pressPose.heading();
            // A camera snapshot on the 1st LT and every 5th (Tupu, 19-dec: is the exposure off?). It is an HTTP call to
            // the Limelight, so it runs on its own thread; the images stay on the camera (its web UI, Snapshots).
            ltPresses++;
            if (SNAPSHOTS && (ltPresses == 1 || ltPresses % 5 == 0)) {
                String name = String.format(java.util.Locale.US, "lt%02d_%s", ltPresses, frameBlue ? "blue" : "red");
                new Thread(() -> robot.hardware.limelight.captureSnapshot(name)).start();
                record("snapshot " + name, now);
            }
        }
        enter(shot == Shot.LT ? Phase.ALIGN : Phase.PULSE, now);
    }

    /**
     * LT's turn: a heading PD (FicHeadingPid) to the aim heading (Tupu, 19-dec: the per-frame camera turn never turned
     * the robot). The aim heading comes from, in order: a new camera frame with our tags (IMU heading - the tag error,
     * so it holds between frames), the AUTO pose's bearing to the quadrant's CELL, the driver-frame angle measured in the
     * pit (USE_DRIVER_AIM), or the heading at the press. Fires once aligned for FicHeadingPid.ALIGNED_S, with no target
     * at all after 1 s, and after LT_MAX_ALIGN_S whatever the aim.
     */
    private double ltTurn(double now) {
        Pose pose = odometry.pose();
        // Crossing the field's middle with LT still held switches to that half's CELL (Tupu, 19-dec), with
        // CELL_SWITCH_IN of hysteresis so it does not flip on the line.
        if (poseKnown && ltCell != FicAutoShoot.Cell.AUTO) {
            double c = FicThreeTipAuto.FIELD_CENTER_IN, own = frameBlue ? 2 * c - pose.y() : pose.y();
            FicAutoShoot.Cell half = own < c - CELL_SWITCH_IN ? FicAutoShoot.Cell.B
                    : own > c + CELL_SWITCH_IN ? FicAutoShoot.Cell.A : ltCell;
            if (half != ltCell) {
                ltCell = quadrantCell();
                vision = new FicTeleOpAim(robot.limelight, frameBlue, ltCell);
                sawAim = false;
                alignedSince = -1;
                record("cell_switch", now);
            }
        }
        double h = pose.heading();
        boolean fresh = robot.limelight.isNewFrame() && robot.limelight.hasFreshResult();
        double tagError = fresh ? vision.errorDeg() : Double.NaN;
        if (Double.isFinite(tagError)) {
            sawAim = true;
            aimTarget = h - FicAutoShoot.TURN_SIGN * Math.toRadians(tagError);
            aimSource = "VISION";
        } else if (!sawAim) {
            double bearing = cellBearing();
            if (!Double.isNaN(bearing)) {
                aimTarget = bearing;
                aimSource = "ODOMETRY -> CELL";
            } else if (USE_DRIVER_AIM) {
                double driverDeg = frameBlue ? DRIVER_AIM_DEG_BLUE : DRIVER_AIM_DEG_RED;
                aimTarget = h + FicHeadingPid.error(Math.toRadians(driverDeg), robot.drivetrain.getFieldHeadingRadians());
                aimSource = "DRIVER ANGLE";
            } else {
                aimTarget = pressPose.heading();
                aimSource = "NO TARGET (press heading)";
            }
        }
        double turn = headingPid.update(aimTarget, h, odometry.velocity().omega);
        double err = headingPid.lastErrorDeg();
        if (aimLog != null) aimLog.row(phase, aimSource, fresh, robot.limelight.isConnected(),
                java.util.Arrays.toString(robot.limelight.visibleTagIds()).replace(',', ' '),
                fmt(tagError), fmt(Math.toDegrees(aimTarget)), fmt(Math.toDegrees(h)), fmt(err), fmt(turn));
        lastTagError = tagError;
        if (phase == Phase.ALIGN) {
            String fire = null;
            if (Math.abs(err) <= FicHeadingPid.TOL_DEG) {
                if (alignedSince < 0) alignedSince = now;
                else if (now - alignedSince >= FicHeadingPid.ALIGNED_S) fire = "aligned";
            } else alignedSince = -1;
            if (fire == null && aimSource.startsWith("NO TARGET") && now - shotStart >= 1.0) fire = "no_target";
            if (fire == null && now - shotStart >= LT_MAX_ALIGN_S) fire = "align_timeout";
            if (fire != null) {
                holdHeading = aimTarget;
                record(fire, now);
                enter(Phase.PULSE, now);
            }
        }
        return turn;
    }

    /** Driver's sticks: field-centric all match unless Share/Back switched to robot-centric. */
    private void drive(double forward, double strafe, double turn) {
        if (robotCentric) robot.drivetrain.driveRobotCentric(forward, strafe, turn);
        else robot.drivetrain.driveFieldCentric(forward, strafe, turn);
    }

    private static String fmt(double v) {
        return Double.isFinite(v) ? String.format(java.util.Locale.US, "%.2f", v) : "";
    }

    /** Turn power that holds holdHeading (same gains as holdPose). */
    private double headingHoldTurn() {
        double e = holdHeading - odometry.pose().heading();
        return -HOLD_HEADING_KP * Math.atan2(Math.sin(e), Math.cos(e)) + HOLD_HEADING_KD * odometry.velocity().omega;
    }

    private void holdPose(double visionTurn) {
        Pose pose = odometry.pose();
        Velocity velocity = odometry.velocity();
        double x = HOLD_POSITION_KP * (pressPose.x() - pose.x()) - HOLD_POSITION_KD * velocity.vx;
        double y = HOLD_POSITION_KP * (pressPose.y() - pose.y()) - HOLD_POSITION_KD * velocity.vy;
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double headingError = holdHeading - pose.heading();
        // Pedro: +Y is left of +X, and positive angles are CCW. Drivetrain: strafe right, rotate CW.
        double forward = cos * x + sin * y;
        double right = sin * x - cos * y;
        double turn = -HOLD_HEADING_KP * Math.atan2(Math.sin(headingError), Math.cos(headingError))
                + HOLD_HEADING_KD * velocity.omega;
        robot.drivetrain.driveRobotCentric(limitHold(forward), limitHold(right),
                Double.isNaN(visionTurn) ? limitHold(turn) : visionTurn);
    }

    private double updateShot(double now) {
        if (phase == Phase.CANCELLED) return 0;
        // The outtake pulse comes first, before the flywheel spins up to the shot (Tupu, 19-dec: it frees the gate
        // before anything loads the shooter); until then the wheel stays at idle.
        boolean early = phase == Phase.ALIGN || phase == Phase.PULSE;
        double target = early ? IDLE_RPM : shotRpm();
        if (robot.shooter.getTargetRPM() != target) settledSince = -1;
        robot.shooter.setTargetRPM(target);
        if (phase == Phase.PULSE) {
            if (now - phaseStart < PULSE_SECONDS) return PULSE_POWER;
            enter(Phase.SPIN_UP, now);
            return 0;   // the shot's RPM is set next loop; on speed is judged against it
        }
        if (phase == Phase.SPIN_UP && onSpeed(now)) {
            gateOpen = true;
            enter(Phase.GATE_LEAD, now);
        }
        // RT waits the same gate lead as AutoShoot and the AUTO: pushing while the gate is half open jammed the balls
        // against it (robot, 17-dec: drops of 857-1071 rpm with 0.05 s; 0.17 s fed cleanly, 4 of 4).
        if (phase == Phase.GATE_LEAD && now - phaseStart >= FicAutoShoot.GATE_LEAD_S) {
            if (shot == Shot.LT) pacer = new BurstPacer();
            enter(Phase.FIRING, now);
        }
        if (phase != Phase.FIRING) return 0;

        double feedTime = now - phaseStart;
        if (shot == Shot.RT) {
            if (feedTime >= FicAutoShoot.FEED_S) signalBurst(now);
            return SHOOT_INTAKE_POWER;
        }
        boolean push = pacer.update(feedTime, robot.shooter.getRPMError());
        if (pacer.done(feedTime)) {
            gateOpen = false;
            signalBurst(now);
            enter(Phase.DONE, now);
            return 0;
        }
        return push ? INTAKE_POWER : 0;
    }

    private boolean onSpeed(double now) {
        if (!robot.shooter.isAtTargetRPM() || robot.shooter.getTargetRPM() <= 0) {
            settledSince = -1;
            return false;
        }
        if (settledSince < 0) settledSince = now;
        return shot == Shot.RT || now - settledSince >= FicAutoShoot.SETTLE_S;
    }

    private void signalBurst(double now) {
        if (rumbleSent) return;
        rumbleSent = true;
        gamepad1.rumble(200);
        record("burst_complete", now);
    }

    private void record(String event, double now) {
        log.row(event, shot, now - shotStart, Math.toDegrees(holdHeading), shotRpm());
    }

    private void enter(Phase next, double now) {
        phase = next;
        phaseStart = now;
    }

    /** Our CELL in the robot's half (Tupu, 19-dec): in our own frame (blue = point reflection), the audience half
     *  (y under the centre) is SHOOT_FIRST's CELL B, the far half SHOOT_SECOND's CELL A. */
    private FicAutoShoot.Cell quadrantCell() {
        if (!poseKnown) {
            cellText = "raised (no AUTO pose)";
            return FicAutoShoot.Cell.AUTO;
        }
        double c = FicThreeTipAuto.FIELD_CENTER_IN, y = odometry.pose().y();
        double own = frameBlue ? 2 * c - y : y;
        FicAutoShoot.Cell cell = own < c ? FicAutoShoot.Cell.B : FicAutoShoot.Cell.A;
        cellText = String.format("%s (y %.0f in)", cell == FicAutoShoot.Cell.B ? "near (B)" : "far (A)", own);
        return cell;
    }

    /** Heading (rad, red frame) that puts the shooter, at the robot's back, on the LT CELL; NaN without an AUTO pose. */
    private double cellBearing() {
        if (!poseKnown || ltCell == FicAutoShoot.Cell.AUTO) return Double.NaN;
        double c = FicThreeTipAuto.FIELD_CENTER_IN;
        double x = CELL_X, y = ltCell == FicAutoShoot.Cell.A ? CELL_A_Y : CELL_B_Y;
        if (frameBlue) {
            x = 2 * c - x;
            y = 2 * c - y;
        }
        Pose p = odometry.pose();
        return Math.atan2(y - p.y(), x - p.x()) + Math.PI;
    }

    /** Rising edge of a button from its raw state, read once per loop (like FicSubsystemTest, whose LB moves the pala
     *  on the robot; Tupu, 19-dec: with the SDK's xWasPressed() edges the operator's LB/RB did nothing). */
    private boolean pressed(int button, boolean down) {
        boolean edge = down && !held[button];
        held[button] = down;
        return edge;
    }

    private double shotRpm() {
        return Math.max(0, SHOOT_RPM + rpmOffset);
    }

    private static double limitHold(double power) {
        return Range.clip(power, -HOLD_MAX_POWER, HOLD_MAX_POWER);
    }

    private double operatorIntake() {
        if (intakeMode == IntakeMode.IN) return INTAKE_POWER;
        if (intakeMode == IntakeMode.OUT) return OUTTAKE_POWER;
        return 0;
    }

    /** The only writer of the pala servo in this OpMode: nothing until the operator's first LB/RB, then where they
     *  left it. Every write goes to FicTeleOpFinalScoop.csv. */
    private void writeScoop() {
        if (Double.isNaN(scoopPos) || scoopPos == lastScoopCommand) return;
        scoopServo.setPosition(scoopPos);
        lastScoopCommand = scoopPos;
        ServoScoopIO.lastCommanded = scoopPos;
        scoopLog.row("write", fmt(scoopPos), gamepad2.left_bumper, gamepad2.right_bumper, fmt(gamepad2.left_trigger),
                fmt(gamepad2.right_trigger));
    }

    /** Limelight, every new frame, to judge the exposure (Tupu, 19-dec): tags seen, their area, latency, pipeline. */
    private void logCamera(double now) {
        org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs in = robot.limelight.getInputs();
        if (in.frameTimestampMs == lastFrameMs) return;
        lastFrameMs = in.frameTimestampMs;
        StringBuilder ids = new StringBuilder(), areas = new StringBuilder();
        for (int k = 0; k < in.tagIds.length; k++) {
            ids.append(k > 0 ? " " : "").append(in.tagIds[k]);
            areas.append(k > 0 ? " " : "").append(String.format(java.util.Locale.US, "%.3f", in.tagAreaPercent[k]));
        }
        camLog.row(shot, in.connected, in.hasResult, in.pipelineIndex, in.tagIds.length, ids, areas, fmt(in.txDeg),
                fmt(in.tyDeg), in.stalenessMs, fmt(in.captureLatencyMs), fmt(in.targetingLatencyMs));
    }

    private void writeGate() {
        double base = gateOpen ? FicBotConstants.Gate.OPEN_POSITION : FicBotConstants.Gate.CLOSED_POSITION;
        double position = Range.clip(base + gateSteps * 0.01, 0, 1);
        if (position != lastGateCommand) {
            gateServo.setPosition(position);
            lastGateCommand = position;
        }
    }
}
