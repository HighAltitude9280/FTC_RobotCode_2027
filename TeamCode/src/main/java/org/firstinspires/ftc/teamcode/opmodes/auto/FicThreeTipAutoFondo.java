package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;

/**
 * Complementary AUTO (Tupu, 19-dec, no pala): for a partner that runs the wall AUTO. START against the far wall, intake
 * touching it, shooter toward the second CELL; waits WAIT_S (default 6 s, so the partner's AUTO goes first), then the
 * PRELOAD at the second CELL only (never the first: it does not cross the field), then PARK at the TOP end of the
 * LOADING ZONE.
 *
 * <p>Init (gamepad1): dpad left/right = WAIT_S -/+ 1 s (0..20); back = field correction.
 */
public abstract class FicThreeTipAutoFondo extends FicThreeTipAutoPared {
    /** START (RED Pedro inches): square on the far wall (141.17 in), intake touching it (front 8.72 in, CAD), x 60.0 as
     *  FAR_WALL: 1.1 in clear of the far FLOWER's base (x <= 50.5) and 2.2 in of the centre line (70.6). Legal start
     *  (G304): our half, touching the wall, not in a FLOWER nor the LOADING ZONE. */
    static final double[] FONDO_START = {60.0, 132.45, 90.0};
    /** The volley's pose: 1.5 in off the wall so the turn to the mouth (57.8, 91.7) does not put a corner into it;
     *  ~39.4 in to the mouth, as the wall shot's ~41 in, so FAR_WALL_RPM (2160). */
    static final double[] FONDO_AIM = {60.0, 131.0, 86.8};
    /** Seconds from START before it moves (Tupu, 19-dec: default 6). Init dpad left/right. */
    public static double WAIT_S = 6.0;

    private boolean lastLeft, lastRight;

    { partner = Partner.BOTTOM; }   // the partner's PARK end is the BOTTOM: we park at the TOP

    /** PARK (RED Pedro in), beside a Fic Pared partner (twin, 19-dec). y: the TOP end of the LOADING ZONE (y 94.5..117.2),
     *  1.7 in clear of Fic Pared parked at its BOTTOM (y 100, 16.7 in wide: up to 108.4) and 7.1 in into the zone (the
     *  shared PARK_Y_PARTNER_BOTTOM, 111, overlapped it by 6 in). x: Fic Pared goes up its lane (x 28, from x 19.6) to
     *  FAR_WALL at ~12 s, after this robot has parked: at PARK_X (14, to x 22.5) it pushed it 9 in out of the zone.
     *  At 10.5 it is 1.6 in clear of the lane and 2.0 in off the side wall (LEAVE). */
    static final double FONDO_PARK_X = 10.5, FONDO_PARK_Y = 118.5;

    @Override
    protected double[] parkPose() {
        return new double[]{FONDO_PARK_X, FONDO_PARK_Y, 180.0};
    }

    @Override
    protected String routeName() { return "Fondo"; }

    @Override
    protected double[] startPose() {
        return FicStartCorrection.correct(FONDO_START);
    }

    @Override
    protected double volleyRpm(double[] aim, boolean first) {
        return aim == FONDO_AIM ? FAR_WALL_RPM : super.volleyRpm(aim, first);
    }

    @Override
    protected void readSelection() {
        if (gamepad1.dpad_left && !lastLeft) WAIT_S = Math.max(0.0, WAIT_S - 1.0);
        if (gamepad1.dpad_right && !lastRight) WAIT_S = Math.min(20.0, WAIT_S + 1.0);
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        if (gamepad1.back && !lastBack) FicStartCorrection.next();
        lastBack = gamepad1.back;
        partner = Partner.BOTTOM;
        mode = Mode.QUALIS;
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine("Fondo: dpad left/right = wait -/+ 1 s; back = field. PRELOAD at CELL 2, PARK TOP");
        telemetry.addData("wait", "%.0f s", WAIT_S);
        startTelemetry();
    }

    @Override
    protected void startTelemetry() {
        telemetry.addData("field", FicStartCorrection.summary());
        Pose s = pose(FONDO_START);
        telemetry.addData("START " + (isBlue() ? "BLUE" : "RED"),
                FicStartCorrection.describe(s.x(), s.y(), Math.toDegrees(s.heading())));
        telemetry.addLine(FicStartCorrection.placement(isBlue(), FONDO_START, 2 * FIELD_CENTER_IN));
        telemetry.addLine(FicStartCorrection.FRAME);
    }

    @Override
    protected void extraTelemetry() {
        telemetry.addData("wait", "%.0f s", WAIT_S);
        telemetry.addData("park", "TOP");
    }

    @Override
    protected void route() {
        segment("wait");
        follower.hold(pose(FONDO_START));
        while (opModeIsActive() && t() < WAIT_S) loop("wait");
        segment("shoot 1");
        drive(pose(FONDO_AIM), 1.5);
        volley(FONDO_AIM, false, false, carried);   // CELL 2 only, no look: it never crosses to the first CELL
        carried = 0;
    }
}
