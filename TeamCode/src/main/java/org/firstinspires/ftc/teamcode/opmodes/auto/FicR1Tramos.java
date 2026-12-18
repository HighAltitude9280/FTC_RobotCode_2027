package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.limelight.LimelightIOInputs;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * R1 by segments, chassis only: the same route, poses and paths as FicThreeTipAutoR1 (its route() runs unchanged),
 * with the shooter, gate, intake and camera off. At the end of each segment the robot holds where it is and waits for
 * gamepad1 A, so the team can tape-measure it against the target on the telemetry.
 *
 * What differs from the real AUTO (FicThreeTipAuto.chassisOnly):
 *  - a volley drives to its aim pose and holds it until on it for SETTLE_S (no spin-up, no gate, no feed time), then
 *    counts its balls as fired: the belief is a clean QUALIS run (shoot 1 -> first CELL, TIP; 2a and 2b -> second CELL,
 *    TIP; 3a and 3b -> first CELL). No Limelight look, so no fallback, recheck or spare detours.
 *  - no time check: every segment runs (fits(), worth*(), LAST_RELEASE_S and PARK's clock are off; PARK's leg times
 *    out at CHASSIS_PARK_S). The pauses are left out of the route clock t().
 *  - the creeps (partner pre-loads, GARDEN) are the real ones with the intake off: forward at CREEP_POWER until the
 *    stop coordinate, a stall (a wall, the partner, balls) or their timeout. Their stop coordinate lies past the wall,
 *    so the target shown is the wall contact (WALL_CONTACT_IN). The FLOWER pulls are the real pull() (square at the pre
 *    point, in at CONTACT_POWER, FLOWER_PRESS_S on the base): with a FLOWER there the body stops ~0.5 in short, at its base.
 *  - at a pause it holds the pose it reached (a pull would otherwise keep pushing the FLOWER); the next segment starts
 *    from there, as the real route starts each leg from the robot's pose.
 *
 * Init (gamepad1): dpad up/down = first segment (all, or start from segment k: put the robot by hand at the end pose
 * of segment k-1, shown on the telemetry, with no field correction, since it is measured from the walls); dpad right
 * = partner NO-SHOW/TOP/BOTTOM (its pre-loads in a ROW); X/Y/B = field TALLER/PRACTICA/EVENTO (FicStartCorrection,
 * applied to START only). Turn the Driver Station's 30 s AUTO timer off: the pauses make the run longer than 30 s.
 *
 * Log (RunLog): the header has the build commit, alliance, field and its correction, partner and first segment; one
 * row per segment end ("end") and per A press ("continue"), and one "stopped" row if it is stopped first, poses in field inches (Pedro, origin at the red
 * audience-side corner) and headings in degrees.
 *
 * Camera log (second RunLog, FicR1TramosCam{Red,Blue}): the Limelight keeps polling (robot.periodic) though nothing
 * acts on it; one row per control loop with the segment, the believed pose and every tag 30-45 in view (tx/ty/ta), the
 * frame's age and the MegaTag poses, so the tags at each aim pose can be read against the pose the robot believed. At
 * every segment end the Limelight also saves a snapshot named "tramos_<k>_<segment>" (an HTTP call, only while paused).
 */
public abstract class FicR1Tramos extends FicThreeTipAutoR1 {
    /** R1's segments, by its step names, in the order the route runs them. */
    static final String[] SEGMENTS = {"shoot 1", "partner pre-loads", "shoot 2a", "far flower", "shoot 2b",
            "side flower", "shoot 3a", "garden", "shoot 3b", "park"};
    /** Robot centre with its front touching a wall: START is squared against the audience wall at this distance (the
     *  side wall gives 8.45 in, LZ_STOP_X_IN's note). */
    static final double WALL_CONTACT_IN = START[1];

    private RunLog log, cam;
    private double lastFrameMs = Double.NaN;
    /** First CELL tag id and how many (30-45), as FicLimelightLog. */
    static final int FIRST_TAG = 30, N_TAGS = 16;
    /** First segment run (0 = all), the one running (-1 = none yet, or skipped) and when it started (route clock). */
    private int startSeg = 0, running = -1;
    private double segStartS = 0.0;
    private boolean paused = false, stopped = false;
    private boolean lastUp = false, lastDown = false, lastRight = false;

    @Override
    protected String routeName() { return "R1 Tramos"; }

    @Override
    public void runOpMode() {
        chassisOnly = true;
        stepMode = true;
        aimByTags = false;
        shortTipCheck = false;
        layout = Layout.ROW;
        log = RunLog.open("FicR1Tramos" + (isBlue() ? "Blue" : "Red"), "event", "segment", "target_x_in",
                "target_y_in", "target_h_deg", "x_in", "y_in", "h_deg", "seg_s", "route_s");
        String[] cols = new String[13 + 3 * N_TAGS + 9];
        int c = 0;
        for (String n : new String[]{"what", "segment", "paused", "x_in", "y_in", "h_deg", "route_s", "connected",
                "valid", "new_frame", "staleness_ms", "capture_lat_ms", "targeting_lat_ms"}) cols[c++] = n;
        for (int k = 0; k < N_TAGS; k++) {
            cols[c++] = "tx_" + (FIRST_TAG + k);
            cols[c++] = "ty_" + (FIRST_TAG + k);
            cols[c++] = "ta_" + (FIRST_TAG + k);
        }
        for (String n : new String[]{"n_tags", "mt1_x_m", "mt1_y_m", "mt1_yaw_deg", "mt2_x_m", "mt2_y_m",
                "mt2_yaw_deg", "mt_tags", "note"}) cols[c++] = n;
        cam = RunLog.open("FicR1TramosCam" + (isBlue() ? "Blue" : "Red"), cols);
        try {
            super.runOpMode();
        } finally {
            log.close();
            cam.close();
        }
    }

    @Override
    protected void readSelection() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, right = gamepad1.dpad_right;
        if (up && !lastUp) startSeg = (startSeg + 1) % SEGMENTS.length;
        if (down && !lastDown) startSeg = (startSeg + SEGMENTS.length - 1) % SEGMENTS.length;
        if (right && !lastRight) partner = Partner.values()[(partner.ordinal() + 1) % Partner.values().length];
        lastUp = up; lastDown = down; lastRight = right;
        if (gamepad1.x) FicStartCorrection.select(FicStartCorrection.Field.TALLER);
        if (gamepad1.y) FicStartCorrection.select(FicStartCorrection.Field.PRACTICA);
        if (gamepad1.b) FicStartCorrection.select(FicStartCorrection.Field.EVENTO);
    }

    @Override
    protected void initTelemetry() {
        telemetry.addData("init", "R1 Tramos, chassis only: dpad up/down = first segment, dpad right = partner, "
                + "X/Y/B = field TALLER/PRACTICA/EVENTO. Driver Station 30 s timer OFF. A = next segment while running.");
        telemetry.addData("first segment", startSeg == 0 ? "all (1 " + SEGMENTS[0] + " .. 10 park)"
                : (startSeg + 1) + " " + SEGMENTS[startSeg]);
        telemetry.addData("partner", partner.name());
        startTelemetry();
        if (startSeg > 0) {
            Pose p = pose(segmentEnd(startSeg - 1));
            telemetry.addData("PLACE AT", "end of %d %s: %s (no field correction)", startSeg, SEGMENTS[startSeg - 1],
                    FicStartCorrection.describe(p.x(), p.y(), Math.toDegrees(p.heading())));
        } else {
            Pose p = pose(startPose());
            telemetry.addData("follower start", FicStartCorrection.describe(p.x(), p.y(), Math.toDegrees(p.heading())));
        }
        telemetry.addData("log", log.error() == null ? log.fileName() : "off: " + log.error());
    }

    /** Start from a later segment: the robot is at the end of the one before, as the code believes it (nominal). */
    @Override
    protected double[] placedPose() {
        return startSeg == 0 ? startPose() : segmentEnd(startSeg - 1);
    }

    @Override
    protected void onStart() {
        double[] c = FicStartCorrection.of(FicStartCorrection.selected());
        double[] p = placedPose();
        log.header("alliance", isBlue() ? "BLUE" : "RED")
                .header("field", FicStartCorrection.selected().name())
                .header("start_dx_in", c[0]).header("start_dy_in", c[1]).header("start_dh_deg", c[2])
                .header("partner", partner.name())
                .header("first_segment", (startSeg + 1) + " " + SEGMENTS[startSeg])
                .header("placed_red", String.format(java.util.Locale.US, "%.2f %.2f %.1f", p[0], p[1], p[2]))
                .header("frame", "field inches, origin at the red audience-side corner; heading deg");
    }

    /** Nominal end pose (RED) of segment i of a clean QUALIS run (the belief chassis-only follows). */
    protected double[] segmentEnd(int i) {
        switch (i) {
            case 0: case 6: case 8: return aimFor(true);
            case 1: return partnerEnd();
            case 2: case 4: return aimFor(false);
            case 3: return FLOWER_FAR;
            case 5: return FLOWER_SIDE;
            case 7: return new double[]{GARDEN_PRE[0], WALL_CONTACT_IN, GARDEN_PRE[2]};
            default: return parkPose();
        }
    }

    /** Where partnerPickup() ends (ROW): its creep's stop, or the side wall for a no-show (the stop is past it). With a
     *  partner and its balls there, the creep stalls on them a little short of this. */
    private double[] partnerEnd() {
        switch (partner) {
            case TOP: return new double[]{PARTNER_PICK_X, PARTNER_FAR_STOP_Y, 90.0};
            case BOTTOM: return new double[]{PARTNER_PICK_X, PARTNER_NEAR_STOP_Y, 270.0};
            default: return new double[]{WALL_CONTACT_IN, LZ_MID_Y, 180.0};
        }
    }

    private static int indexOf(String name) {
        for (int i = 0; i < SEGMENTS.length; i++) if (SEGMENTS[i].equals(name)) return i;
        return -1;
    }

    @Override
    protected void segment(String name) {
        if (!stopCheck() && running >= 0) pauseAtEnd();
        if (stopCheck()) { step = name; skipping = true; return; }   // the rest of the route returns at once
        step = name;
        int i = indexOf(name);
        skipping = i < startSeg;
        running = skipping ? -1 : i;
        segStartS = t();
    }

    @Override
    protected void endSegments() {
        if (!stopCheck() && running >= 0) { record("end"); snapshot(); }
        log.flush();
        cam.flush();
    }

    /** After STOP (by hand, or the Driver Station's 30 s timer): one "stopped" row for the segment that was running or
     *  paused, then no more rows (the route unwinds without moving). True once stopped. */
    private boolean stopCheck() {
        if (opModeIsActive()) return false;
        if (!stopped && running >= 0) { record("stopped"); log.flush(); cam.flush(); }
        stopped = true;
        return true;
    }

    /** End of a segment: log it, hold where the robot is, wait for a fresh A press, log it. */
    private void pauseAtEnd() {
        record("end");
        log.flush();
        follower.hold(follower.pose());
        paused = true;
        snapshot();
        ElapsedTime p = new ElapsedTime();
        boolean released = !gamepad1.a;
        while (opModeIsActive()) {
            loop("pause");
            if (!gamepad1.a) released = true;
            else if (released) break;
        }
        if (!opModeIsActive()) return;
        pausedS += p.seconds();
        paused = false;
        record("continue");
    }

    /** The base loop, then one camera row. */
    @Override
    protected void loop(String what) {
        super.loop(what);
        camRow(what, "");
    }

    private void camRow(String what, String note) {
        LimelightIOInputs in = robot.limelight.getInputs();
        boolean newFrame = in.hasResult && in.frameTimestampMs != lastFrameMs;
        if (in.hasResult) lastFrameMs = in.frameTimestampMs;
        Object[] row = new Object[13 + 3 * N_TAGS + 9];
        Pose r = follower.pose();
        int c = 0;
        row[c++] = what;
        row[c++] = running >= 0 ? SEGMENTS[running] : "";
        row[c++] = paused ? 1 : 0;
        row[c++] = r.x();
        row[c++] = r.y();
        row[c++] = Math.toDegrees(r.heading());
        row[c++] = t();
        row[c++] = in.connected ? 1 : 0;
        row[c++] = in.hasResult ? 1 : 0;
        row[c++] = newFrame ? 1 : 0;
        row[c++] = in.stalenessMs;
        row[c++] = in.captureLatencyMs;
        row[c++] = in.targetingLatencyMs;
        Object[] tags = new Object[3 * N_TAGS];
        java.util.Arrays.fill(tags, "");
        for (int k = 0; k < in.tagIds.length; k++) {
            int i = in.tagIds[k] - FIRST_TAG;
            if (i < 0 || i >= N_TAGS) continue;
            tags[3 * i] = in.tagTxDeg[k];
            tags[3 * i + 1] = in.tagTyDeg[k];
            tags[3 * i + 2] = k < in.tagAreaPercent.length ? in.tagAreaPercent[k] : "";
        }
        for (Object o : tags) row[c++] = o;
        row[c++] = in.tagIds.length;
        row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1XMeters : "";
        row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1YMeters : "";
        row[c++] = in.hasBotposeMt1 ? (Object) in.botposeMt1YawDeg : "";
        row[c++] = in.hasBotpose ? (Object) in.botposeXMeters : "";
        row[c++] = in.hasBotpose ? (Object) in.botposeYMeters : "";
        row[c++] = in.hasBotpose ? (Object) in.botposeYawDeg : "";
        row[c++] = in.botposeTagCount;
        row[c] = note;
        cam.row(row);
    }

    /** Snapshot on the Limelight at a segment end (while paused: it is an HTTP call), noted in the camera log. */
    private void snapshot() {
        String name = String.format(Locale.US, "tramos_%d_%s", running + 1, SEGMENTS[running].replace(' ', '_'));
        boolean ok = false;
        try {
            ok = robot.hardware.limelight.captureSnapshot(name);
        } catch (RuntimeException e) {
            ok = false;
        }
        camRow("snapshot", name + (ok ? " ok" : " FAILED"));
        cam.flush();
    }

    private void record(String event) {
        Pose g = pose(segmentEnd(running)), r = follower.pose();
        log.row(event, SEGMENTS[running], g.x(), g.y(), Math.toDegrees(g.heading()), r.x(), r.y(),
                Math.toDegrees(r.heading()), t() - segStartS, t());
    }

    @Override
    protected void extraTelemetry() {
        if (running < 0) return;
        Pose g = pose(segmentEnd(running)), r = follower.pose();
        telemetry.addData("segment", "%d/%d %s%s", running + 1, SEGMENTS.length, SEGMENTS[running],
                paused ? "  PAUSED: A = continue" : "");
        telemetry.addData("target", FicStartCorrection.describe(g.x(), g.y(), Math.toDegrees(g.heading())));
        telemetry.addData("believed", FicStartCorrection.describe(r.x(), r.y(), Math.toDegrees(r.heading())));
        telemetry.addData("field", FicStartCorrection.summary());
        telemetry.addData("log", log.error() == null ? log.fileName() : "off: " + log.error());
        telemetry.addData("cam log", cam.error() == null ? cam.fileName() : "off: " + cam.error());
    }
}
