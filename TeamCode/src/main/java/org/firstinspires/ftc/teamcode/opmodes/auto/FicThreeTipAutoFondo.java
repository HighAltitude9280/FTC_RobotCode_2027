package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;

import java.util.Locale;

/**
 * Complementary AUTO (Tupu, 19-dec, no pala), every number editable so it stays out of any partner's way: waits, shoots
 * the PRELOAD from a chosen pose at a chosen CELL, optionally waits again and goes by a via point, then parks where it
 * is told (or not at all).
 *
 * <p>Everything is a public static in FicFondoConfig: Panels edits it live, and the INIT menu on gamepad1 edits the most
 * used ones without a laptop:
 * <ul>
 *   <li>dpad up/down: choose the line (the cursor "&gt;" in the telemetry);</li>
 *   <li>dpad left/right: change it (times 0.5 s, poses 0.5 in, headings 5 deg, rpm 20; on/off and presets toggle);</li>
 *   <li>back: field correction (FicStartCorrection), as in the other AUTOs.</li>
 * </ul>
 * Poses are RED Pedro inches (the blue AUTO mirrors them). Defaults: the 19-dec plan beside Fic Pared, tested in the
 * twin (Fondo + replayed Fic Pared: 2 TIPs, LEAVE and PARK of both, 6/6): START against the far wall, wait 6 s, the
 * PRELOAD at the second CELL from 1.5 in off the wall, PARK at the TOP end of the LOADING ZONE.
 *
 * <p>Changing a pose moves the robot where no twin run has checked it: check START, the volley pose and the PARK against
 * the partner's path before a match (where it starts, its volleys, its PARK end and when it gets there).
 */
public abstract class FicThreeTipAutoFondo extends FicThreeTipAutoPared {

    /** PARK presets (RED Pedro in). TOP: the TOP end of the LOADING ZONE (y 94.5..117.2), clear of a Fic Pared parked at
     *  the BOTTOM (y 100, up to 108.4) and of its lane (x 28, from 19.6), 2.0 in off the side wall (LEAVE). BOTTOM: the
     *  mirror, for a partner parked at the TOP end (y 111, down to 102.6): y 93 reaches 101.4, 6.9 in into the zone
     *  [supuesto: not run in the twin]. */
    static final double[][] PARK_PRESETS = {{10.5, 118.5, 180.0}, {10.5, 93.0, 180.0}};
    static final String[] PRESET_NAMES = {"TOP", "BOTTOM", "custom"};
    static final String[] PARTNER_NAMES = {"Fic Pared", "Fic Pared Garden", "custom"};
    /** PARK not before (s) per partner: Fic Pared 0; Fic Pared Garden 18 (twin, 19-dec: it parks by 17.2-17.7 s; at
     *  once, its SHOOT_SECOND volley pushed this robot into the side wall: no LEAVE in 6/6). */
    static final double[] PARTNER_NOT_BEFORE_S = {0.0, 18.0};

    static double notBeforeS() {
        int k = FicFondoConfig.PARTNER;
        return (k >= 0 && k < PARTNER_NOT_BEFORE_S.length) ? PARTNER_NOT_BEFORE_S[k] : FicFondoConfig.PARK_NOT_BEFORE_S;
    }
    /** CELL mouths (RED Pedro in, robot-twin). */
    static final double[] MOUTH_FIRST = {57.8, 49.5}, MOUTH_SECOND = {57.8, 91.7};
    /** Field limits for a robot centre (in): half the frame (8.6) off each wall. */
    static final double MIN_IN = 8.6, MAX_IN = 141.17 - 8.6;

    private static final String[] LINES = {"partner", "wait s", "shoot", "cell", "rpm", "shoot by s", "aim x", "aim y",
            "park", "park preset", "park x", "park y", "park not before s", "via", "via x", "via y", "start x"};
    private int line = 0;
    private boolean lastUp, lastDown, lastLeft, lastRight;
    private double[] aim;

    { partner = Partner.BOTTOM; }

    @Override
    protected String routeName() { return "Fondo"; }

    static double clampIn(double v) { return Math.max(MIN_IN, Math.min(MAX_IN, v)); }

    static double[] startRed() {
        return new double[]{clampIn(FicFondoConfig.START_X), clampIn(FicFondoConfig.START_Y), FicFondoConfig.START_H};
    }

    static double[] aimPose() {
        double x = clampIn(FicFondoConfig.AIM_X), y = clampIn(FicFondoConfig.AIM_Y), h = FicFondoConfig.AIM_H;
        if (FicFondoConfig.AIM_AUTO_H) {
            double[] m = FicFondoConfig.CELL_SECOND ? MOUTH_SECOND : MOUTH_FIRST;
            h = Math.toDegrees(Math.atan2(m[1] - y, m[0] - x)) + 180.0;   // the shooter is on the rear
            h = ((h % 360.0) + 360.0) % 360.0;
        }
        return new double[]{x, y, h};
    }

    @Override
    protected double[] parkPose() {
        int k = FicFondoConfig.PARK_PRESET;
        if (k >= 0 && k < PARK_PRESETS.length) return PARK_PRESETS[k].clone();
        return new double[]{clampIn(FicFondoConfig.PARK_X), clampIn(FicFondoConfig.PARK_Y), FicFondoConfig.PARK_H};
    }

    /** Editing PARK x/y in the menu starts from where the preset was, and makes it custom. */
    static void toCustom() {
        int k = FicFondoConfig.PARK_PRESET;
        if (k >= 0 && k < PARK_PRESETS.length) {
            FicFondoConfig.PARK_X = PARK_PRESETS[k][0]; FicFondoConfig.PARK_Y = PARK_PRESETS[k][1]; FicFondoConfig.PARK_H = PARK_PRESETS[k][2];
        }
        FicFondoConfig.PARK_PRESET = 2;
    }

    @Override
    protected double[] startPose() {
        return FicStartCorrection.correct(startRed());
    }

    @Override
    protected double volleyRpm(double[] a, boolean first) {
        return a == aim ? FicFondoConfig.RPM : super.volleyRpm(a, first);
    }

    @Override
    protected void readSelection() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        if (up && !lastUp) line = (line + LINES.length - 1) % LINES.length;
        if (down && !lastDown) line = (line + 1) % LINES.length;
        int d = (right && !lastRight) ? 1 : (left && !lastLeft) ? -1 : 0;
        if (d != 0) change(line, d);
        lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
        if (gamepad1.back && !lastBack) FicStartCorrection.next();
        lastBack = gamepad1.back;
        partner = Partner.BOTTOM;
        mode = Mode.QUALIS;
    }

    private static void change(int line, int d) {
        switch (line) {
            case 0: FicFondoConfig.PARTNER = (FicFondoConfig.PARTNER + 3 + d) % 3; break;
            case 1: FicFondoConfig.WAIT_S = Math.max(0.0, Math.min(25.0, FicFondoConfig.WAIT_S + 0.5 * d)); break;
            case 2: FicFondoConfig.SHOOT = !FicFondoConfig.SHOOT; break;
            case 3: FicFondoConfig.CELL_SECOND = !FicFondoConfig.CELL_SECOND; break;
            case 4: FicFondoConfig.RPM = Math.max(0.0, FicFondoConfig.RPM + 20.0 * d); break;
            case 5: FicFondoConfig.SHOOT_BY_S = Math.max(0.0, Math.min(30.0, FicFondoConfig.SHOOT_BY_S + 0.5 * d)); break;
            case 6: FicFondoConfig.AIM_X = clampIn(FicFondoConfig.AIM_X + 0.5 * d); break;
            case 7: FicFondoConfig.AIM_Y = clampIn(FicFondoConfig.AIM_Y + 0.5 * d); break;
            case 8: FicFondoConfig.PARK = !FicFondoConfig.PARK; break;
            case 9: FicFondoConfig.PARK_PRESET = (FicFondoConfig.PARK_PRESET + 3 + d) % 3; break;
            case 10: toCustom(); FicFondoConfig.PARK_X = clampIn(FicFondoConfig.PARK_X + 0.5 * d); break;
            case 11: toCustom(); FicFondoConfig.PARK_Y = clampIn(FicFondoConfig.PARK_Y + 0.5 * d); break;
            case 12: FicFondoConfig.PARK_NOT_BEFORE_S = Math.max(0.0, Math.min(29.0, notBeforeS() + 0.5 * d)); FicFondoConfig.PARTNER = 2; break;
            case 13: FicFondoConfig.VIA = !FicFondoConfig.VIA; break;
            case 14: FicFondoConfig.VIA_X = clampIn(FicFondoConfig.VIA_X + 0.5 * d); break;
            case 15: FicFondoConfig.VIA_Y = clampIn(FicFondoConfig.VIA_Y + 0.5 * d); break;
            case 16: FicFondoConfig.START_X = clampIn(FicFondoConfig.START_X + 0.5 * d); break;
            default: break;
        }
    }

    private static String value(int line) {
        switch (line) {
            case 0: return PARTNER_NAMES[Math.max(0, Math.min(2, FicFondoConfig.PARTNER))];
            case 1: return String.format(Locale.US, "%.1f", FicFondoConfig.WAIT_S);
            case 2: return FicFondoConfig.SHOOT ? "on" : "off";
            case 3: return FicFondoConfig.CELL_SECOND ? "2 (second)" : "1 (first)";
            case 4: return String.format(Locale.US, "%.0f", FicFondoConfig.RPM);
            case 5: return String.format(Locale.US, "%.1f", FicFondoConfig.SHOOT_BY_S);
            case 6: return String.format(Locale.US, "%.1f", FicFondoConfig.AIM_X);
            case 7: return String.format(Locale.US, "%.1f", FicFondoConfig.AIM_Y);
            case 8: return FicFondoConfig.PARK ? "on" : "off (stays after the volley)";
            case 9: return PRESET_NAMES[Math.max(0, Math.min(2, FicFondoConfig.PARK_PRESET))];
            case 10: return String.format(Locale.US, "%.1f", parkPoseStatic()[0]);
            case 11: return String.format(Locale.US, "%.1f", parkPoseStatic()[1]);
            case 12: return String.format(Locale.US, "%.1f", notBeforeS());
            case 13: return FicFondoConfig.VIA ? "on" : "off";
            case 14: return String.format(Locale.US, "%.1f", FicFondoConfig.VIA_X);
            case 15: return String.format(Locale.US, "%.1f", FicFondoConfig.VIA_Y);
            case 16: return String.format(Locale.US, "%.1f", FicFondoConfig.START_X);
            default: return "";
        }
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine("Fondo: dpad up/down = line, left/right = change; back = field. Poses RED in.");
        for (int i = 0; i < LINES.length; i++)
            telemetry.addLine((i == line ? "> " : "   ") + LINES[i] + ": " + value(i));
        double[] a = aimPose();
        telemetry.addData("aim heading", "%.1f deg%s", a[2], FicFondoConfig.AIM_AUTO_H ? " (auto)" : "");
        startTelemetry();
    }

    @Override
    protected void startTelemetry() {
        telemetry.addData("field", FicStartCorrection.summary());
        double[] st = startRed();
        Pose s = pose(st);
        telemetry.addData("START " + (isBlue() ? "BLUE" : "RED"),
                FicStartCorrection.describe(s.x(), s.y(), Math.toDegrees(s.heading())));
        telemetry.addLine(FicStartCorrection.placement(isBlue(), st, 2 * FIELD_CENTER_IN));
        telemetry.addLine(FicStartCorrection.FRAME);
    }

    @Override
    protected void extraTelemetry() {
        telemetry.addData("partner", PARTNER_NAMES[Math.max(0, Math.min(2, FicFondoConfig.PARTNER))]);
        telemetry.addData("wait", "%.1f s", FicFondoConfig.WAIT_S);
        telemetry.addData("park", FicFondoConfig.PARK ? String.format(Locale.US, "%s (%.1f, %.1f) not before %.1f s",
                PRESET_NAMES[Math.max(0, Math.min(2, FicFondoConfig.PARK_PRESET))], parkPoseStatic()[0],
                parkPoseStatic()[1], notBeforeS()) : "off");
    }

    @Override
    protected void route() {
        segment("wait");
        follower.hold(pose(startRed()));
        while (opModeIsActive() && t() < FicFondoConfig.WAIT_S) loop("wait");
        if (!FicFondoConfig.SHOOT || carried <= 0) { event = "no volley (SHOOT off)"; return; }
        aim = aimPose();
        double here2aim = travelS(red(follower.pose()), aim);
        if (t() + here2aim + VOLLEY_S > FicFondoConfig.SHOOT_BY_S || (FicFondoConfig.PARK && !fits(here2aim + VOLLEY_S, aim))) {
            event = "no time for the volley: PARK"; return;
        }
        segment("shoot 1");
        travel(pose(aim), Math.max(1.5, 1.5 * here2aim + 1.0));
        volley(aim, !FicFondoConfig.CELL_SECOND, false, carried);   // no look: it never switches CELL
        carried = 0;
    }

    @Override
    protected void park() {
        if (!FicFondoConfig.PARK) { step = "done (no PARK)"; return; }
        // Wait for a partner to pass, but never so long that the PARK no longer fits.
        double[] here = red(follower.pose());
        double latest = AUTO_S - PARK_MARGIN_S - parkTravelS(FicFondoConfig.VIA ? viaPose() : here)
                - (FicFondoConfig.VIA ? travelS(here, viaPose()) : 0.0);
        if (t() < notBeforeS()) {
            segment("wait for PARK");
            follower.hold(pose(here));
            while (opModeIsActive() && t() < Math.min(notBeforeS(), latest)) loop("wait for PARK");
        }
        if (FicFondoConfig.VIA) {
            segment("via");
            double[] v = viaPose();
            travel(pose(v), Math.max(1.5, 1.5 * travelS(red(follower.pose()), v) + 1.0));
        }
        super.park();
    }

    static double[] parkPoseStatic() {
        int k = FicFondoConfig.PARK_PRESET;
        if (k >= 0 && k < PARK_PRESETS.length) return PARK_PRESETS[k];
        return new double[]{clampIn(FicFondoConfig.PARK_X), clampIn(FicFondoConfig.PARK_Y), FicFondoConfig.PARK_H};
    }

    static double[] viaPose() {
        return new double[]{clampIn(FicFondoConfig.VIA_X), clampIn(FicFondoConfig.VIA_Y), FicFondoConfig.VIA_H};
    }
}
