package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs;
import org.firstinspires.ftc.teamcode.util.HubLed;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * Limelight 3A logger for calibrating {@link FicAutoShoot#AIM_TX_A_DEG}, {@link FicAutoShoot#AIM_TX_B_DEG},
 * {@link FicAutoShoot#RAISED_TY_DEG} and the ty table on the real robot: place the robot by tape at an AUTO shot pose,
 * pick the label, press A to mark. Shooter, intake and gate stay off; the sticks drive robot-centric to nudge it.
 *
 * <p>One CSV row per loop (RunLog): the raw reading (valid, staleness, latencies, frame timestamp, pipeline), tx/ty/ta
 * of each CELL tag 30-45 in fixed columns (empty when not in view), the MegaTag1 pose, the IMU heading and the battery.
 *
 * <p>Init: X = BLUE, B = RED (default RED). Run, gamepad1: dpad up = SHOOT_FIRST (CELL B raised, AIM_TX_B_DEG),
 * dpad down = SHOOT_SECOND (CELL A raised, AIM_TX_A_DEG), dpad left = FREE; A = mark (an event row with the mean,
 * std and count of tx/ty/ta of each tag over the new frames of the last {@link #MARK_WINDOW_S} s); B = Limelight
 * snapshot named after the label and mark number.
 */
@Configurable   // Panels: SPIN_RPM
@TeleOp(name = "Fic Limelight Log", group = "Fic")
public class FicLimelightLog extends LinearOpMode {
    public static final int FIRST_TAG = 30, N_TAGS = 16;
    /** Flywheel target while Y spins shooter + intake (the burst series of 17-dec ran at 2160 [measured]). */
    public static double SPIN_RPM = 2160.0;
    public static final double MARK_WINDOW_S = 1.0;
    public static final String[] LABELS = {"SHOOT_FIRST", "SHOOT_SECOND", "FREE"};

    /** One new camera frame: time and tx/ty/ta per tag (NaN when not in view). */
    private static final class Frame {
        final double t;
        final double[] tx = new double[N_TAGS], ty = new double[N_TAGS], ta = new double[N_TAGS];

        Frame(double t) {
            this.t = t;
            java.util.Arrays.fill(tx, Double.NaN);
            java.util.Arrays.fill(ty, Double.NaN);
            java.util.Arrays.fill(ta, Double.NaN);
        }
    }

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        boolean blue = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) blue = true;
            if (gamepad1.b) blue = false;
            telemetry.addData("alliance", blue ? "BLUE" : "RED");
            telemetry.addLine("X = BLUE, B = RED. Run: dpad = label, A = mark, B = snapshot, Y = shooter + intake on/off");
            telemetry.update();
            idle();
        }

        String[] cols = new String[12 + 3 * N_TAGS + 10];
        int c = 0;
        for (String s : new String[]{"event", "label", "mark", "connected", "valid", "new_frame", "staleness_ms",
                "capture_lat_ms", "targeting_lat_ms", "frame_ts_ms", "pipeline", "n_tags"}) cols[c++] = s;
        for (int k = 0; k < N_TAGS; k++) {
            int id = FIRST_TAG + k;
            cols[c++] = "tx_" + id;
            cols[c++] = "ty_" + id;
            cols[c++] = "ta_" + id;
        }
        for (String s : new String[]{"mt1_x_m", "mt1_y_m", "mt1_yaw_deg", "mt_tags", "heading_deg", "volts", "spin", "rpm", "spin_total_s", "note"})
            cols[c++] = s;
        RunLog log = RunLog.open("FicLimelightLog", cols);
        log.header("alliance", blue ? "BLUE" : "RED")
                .header("limelight", String.format(Locale.US,
                        "name=%s;pipeline=%d;poll_hz=%d;max_staleness_ms=%d;tag_size_mm=%.2f",
                        FicBotConstants.Limelight.NAME, FicBotConstants.Limelight.APRILTAG_PIPELINE,
                        FicBotConstants.Limelight.POLL_RATE_HZ, FicBotConstants.Limelight.MAX_STALENESS_MS,
                        FicBotConstants.Limelight.TAG_SIZE_MM))
                .header("mark_window_s", MARK_WINDOW_S)
                .header("labels", "SHOOT_FIRST=AIM_TX_B_DEG;SHOOT_SECOND=AIM_TX_A_DEG;FREE")
                .header("raised_ty_deg", FicAutoShoot.RAISED_TY_DEG);
        HubLed.set(hardwareMap, HubLed.IDLE);

        long t0 = System.nanoTime();
        ArrayDeque<Frame> window = new ArrayDeque<>();
        String label = LABELS[0], lastMark = "-", lastSnap = "-";
        int marks = 0, snaps = 0;
        boolean prevA = false, prevB = false, prevY = false, spin = false;
        double spinTotalS = 0.0, spinFromT = 0.0;
        robot.gate.close();
        double lastFrameMs = Double.NaN;
        try {
            while (opModeIsActive()) {
                robot.periodic();
                robot.drivetrain.driveRobotCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                double t = (System.nanoTime() - t0) / 1e9;
                LimelightIOInputs in = robot.limelight.getInputs();

                if (gamepad1.dpad_up) label = LABELS[0];
                if (gamepad1.dpad_down) label = LABELS[1];
                if (gamepad1.dpad_left) label = LABELS[2];

                boolean newFrame = in.hasResult && in.frameTimestampMs != lastFrameMs;
                if (in.hasResult) lastFrameMs = in.frameTimestampMs;
                Frame f = new Frame(t);
                for (int k = 0; k < in.tagIds.length; k++) {
                    int i = in.tagIds[k] - FIRST_TAG;
                    if (i < 0 || i >= N_TAGS) continue;
                    f.tx[i] = in.tagTxDeg[k];
                    f.ty[i] = in.tagTyDeg[k];
                    f.ta[i] = k < in.tagAreaPercent.length ? in.tagAreaPercent[k] : Double.NaN;
                }
                if (newFrame) window.addLast(f);
                while (!window.isEmpty() && window.peekFirst().t < t - MARK_WINDOW_S) window.removeFirst();

                String event = "", note = "";
                boolean a = gamepad1.a, b = gamepad1.b;
                if (a && !prevA) {
                    marks++;
                    event = "mark";
                    note = summary(window);
                    lastMark = String.format(Locale.US, "#%d %s n=%d", marks, label, window.size());
                    HubLed.set(hardwareMap, HubLed.MARK);
                } else if (b && !prevB) {
                    snaps++;
                    String name = String.format(Locale.US, "%s_m%d_s%d", label, marks, snaps);
                    boolean ok = robot.hardware.limelight.captureSnapshot(name);
                    event = "snapshot";
                    note = name + (ok ? " ok" : " FAILED");
                    lastSnap = note;
                } else if (!a && prevA) {
                    HubLed.set(hardwareMap, HubLed.IDLE);
                }
                prevA = a;
                prevB = b;
                // Y: flywheel at SPIN_RPM and intake in, gate closed (vibration test: does the camera move?)
                boolean y = gamepad1.y;
                if (y && !prevY) {
                    spin = !spin;
                    if (spin) {
                        robot.gate.close();
                        robot.shooter.setTargetRPM(SPIN_RPM);
                        robot.intake.intakeIn();
                        spinFromT = t;
                    } else {
                        robot.shooter.stop();
                        robot.intake.stop();
                        spinTotalS += t - spinFromT;
                    }
                    event = event.isEmpty() ? (spin ? "spin_on" : "spin_off") : event + " " + (spin ? "spin_on" : "spin_off");
                }
                prevY = y;
                double spinNowS = spinTotalS + (spin ? t - spinFromT : 0.0);

                Object[] row = new Object[cols.length];
                c = 0;
                row[c++] = event;
                row[c++] = label;
                row[c++] = marks;
                row[c++] = in.connected ? 1 : 0;
                row[c++] = in.hasResult ? 1 : 0;
                row[c++] = newFrame ? 1 : 0;
                row[c++] = in.stalenessMs;
                row[c++] = in.captureLatencyMs;
                row[c++] = in.targetingLatencyMs;
                row[c++] = in.frameTimestampMs;
                row[c++] = in.pipelineIndex;
                row[c++] = in.tagIds.length;
                for (int i = 0; i < N_TAGS; i++) {
                    row[c++] = cell(f.tx[i]);
                    row[c++] = cell(f.ty[i]);
                    row[c++] = cell(f.ta[i]);
                }
                row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1XMeters : "";
                row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1YMeters : "";
                row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1YawDeg : "";
                row[c++] = in.botposeTagCount;
                row[c++] = robot.drivetrain.getHeadingDegrees();
                row[c++] = robot.hardware.shooter.getBatteryVolts();
                row[c++] = spin ? 1 : 0;
                row[c++] = robot.shooter.getCurrentRPM();
                row[c++] = spinNowS;
                row[c++] = note;
                log.row(row);
                if (!event.isEmpty()) log.flush();

                telemetry.addData("spin", "%s  rpm %.0f  total %.0f s  (Y = shooter + intake on/off)",
                        spin ? "ON" : "off", robot.shooter.getCurrentRPM(), spinNowS);
                telemetry.addData("label", "%s  (up FIRST / down SECOND / left FREE)", label);
                telemetry.addData("last mark", lastMark);
                telemetry.addData("last snap", lastSnap);
                telemetry.addData("frame", "valid=%d stale=%dms cap=%.0f tgt=%.0f pipe=%d win_n=%d",
                        in.hasResult ? 1 : 0, in.stalenessMs, in.captureLatencyMs, in.targetingLatencyMs,
                        in.pipelineIndex, window.size());
                for (int i = 0; i < N_TAGS; i++)
                    if (!Double.isNaN(f.tx[i]))
                        telemetry.addData("tag " + (FIRST_TAG + i), "tx=%.2f ty=%.2f ta=%.3f", f.tx[i], f.ty[i], f.ta[i]);
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
                telemetry.update();
            }
        } finally {
            robot.stopAll();
            HubLed.set(hardwareMap, HubLed.IDLE);
            log.close();
        }
    }

    private static Object cell(double v) {
        return Double.isNaN(v) ? "" : (Object) v;
    }

    /** "id:n/txMean/txStd/tyMean/tyStd/taMean/taStd" per tag seen in the window, space separated (no commas: CSV). */
    static String summary(ArrayDeque<Frame> window) {
        StringBuilder sb = new StringBuilder("frames=").append(window.size());
        for (int i = 0; i < N_TAGS; i++) {
            double[] tx = stats(window, 0, i), ty = stats(window, 1, i), ta = stats(window, 2, i);
            if (tx[0] == 0) continue;
            sb.append(String.format(Locale.US, " %d:%d/%.3f/%.3f/%.3f/%.3f/%.4f/%.4f", FIRST_TAG + i, (int) tx[0],
                    tx[1], tx[2], ty[1], ty[2], ta[1], ta[2]));
        }
        return sb.toString();
    }

    /** {n, mean, population std} of one value of one tag over the window, NaNs skipped. */
    private static double[] stats(ArrayDeque<Frame> window, int what, int i) {
        int n = 0;
        double s = 0, s2 = 0;
        for (Frame f : window) {
            double v = what == 0 ? f.tx[i] : what == 1 ? f.ty[i] : f.ta[i];
            if (Double.isNaN(v)) continue;
            n++;
            s += v;
            s2 += v * v;
        }
        if (n == 0) return new double[]{0, Double.NaN, Double.NaN};
        double m = s / n;
        return new double[]{n, m, Math.sqrt(Math.max(0, s2 / n - m * m))};
    }
}
