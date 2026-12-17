package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;

import java.util.Locale;

/**
 * Where the robot really starts on each field, relative to the nominal START of the Fic AUTOs (FicThreeTipAuto.START,
 * FicPreloadAuto.START_*). The poses in the code never change: a field's correction only tells the follower where the
 * robot really is at the start (follower start pose = START + correction), so every target stays where it is on that
 * field. Measure it once per field (tape from the walls, or the believed pose at a Tramos pause) and it holds for the
 * real AUTOs too.
 *
 * The correction is in the alliance's own frame: dx along RED x, dy along RED y, dh added to the RED heading; for BLUE
 * the AUTOs mirror the corrected pose like every other pose, so a correction means the same for both alliances.
 *
 * The field is chosen at init of every run (Tramos: X/Y/B; the 3-TIP and preload AUTOs: back cycles it) and starts
 * at EVENTO each time (reset()), so a match AUTO never inherits a workshop field. The values are Panels statics: put
 * the measured ones here as defaults so they survive an app restart. Default all 0.
 */
@Configurable   // Panels: the nine values, tuned live per field
public final class FicStartCorrection {
    public enum Field { TALLER, PRACTICA, EVENTO }

    public static double TALLER_DX_IN = 0.0, TALLER_DY_IN = 0.0, TALLER_DH_DEG = 0.0;
    public static double PRACTICA_DX_IN = 0.0, PRACTICA_DY_IN = 0.0, PRACTICA_DH_DEG = 0.0;
    public static double EVENTO_DX_IN = 0.0, EVENTO_DY_IN = 0.0, EVENTO_DH_DEG = 0.0;

    /** The frame of the poses on the telemetry. */
    public static final String FRAME = "Poses: field inches from the RED audience-side corner, x along the audience "
            + "wall, y away from it; BLUE = point reflection through the field centre. Heading = where the intake "
            + "points (0 = +x, 90 = +y).";

    private static Field selected = Field.EVENTO;

    private FicStartCorrection() {}

    public static Field selected() { return selected; }

    /** Back to EVENTO: every AUTO calls it when it starts its init. */
    public static void reset() { selected = Field.EVENTO; }

    public static void select(Field f) { selected = f; }

    /** The next field (back in init). */
    public static void next() {
        Field[] all = Field.values();
        selected = all[(selected.ordinal() + 1) % all.length];
    }

    /** dx (in), dy (in), dh (deg) of a field. */
    public static double[] of(Field f) {
        switch (f) {
            case TALLER: return new double[]{TALLER_DX_IN, TALLER_DY_IN, TALLER_DH_DEG};
            case PRACTICA: return new double[]{PRACTICA_DX_IN, PRACTICA_DY_IN, PRACTICA_DH_DEG};
            default: return new double[]{EVENTO_DX_IN, EVENTO_DY_IN, EVENTO_DH_DEG};
        }
    }

    /** A RED-frame pose {x in, y in, heading deg} moved by the selected field's correction. */
    public static double[] correct(double[] red) {
        double[] c = of(selected);
        return new double[]{red[0] + c[0], red[1] + c[1], red[2] + c[2]};
    }

    /** "EVENTO: dx 0.00 in, dy 0.00 in, dh 0.00 deg". */
    public static String summary() {
        double[] c = of(selected);
        return String.format(Locale.US, "%s: dx %.2f in, dy %.2f in, dh %.2f deg", selected.name(), c[0], c[1], c[2]);
    }

    /**
     * Where to put the robot at a RED-frame start squared against the y = 0 wall (FicThreeTipAuto.START,
     * FicPreloadAuto.START_*), in words, for this alliance. fieldIn = wall to wall (2 x the field centre).
     */
    public static String placement(boolean blue, double[] red, double fieldIn) {
        boolean intakeToWall = Math.abs(Math.IEEEremainder(red[2] - 270.0, 360.0)) < 45.0;
        String end = intakeToWall ? "intake (front)" : "shooter (rear)";
        if (!blue) return String.format(Locale.US, "RED: square against the audience wall (y = 0), %s touching it; "
                + "centre %.2f in (%.1f cm) from the side wall x = 0 and %.2f in (%.1f cm) from the audience wall.",
                end, red[0], red[0] * 2.54, red[1], red[1] * 2.54);
        return String.format(Locale.US, "BLUE: square against the wall opposite the audience (y = %.2f in), %s "
                + "touching it; centre %.2f in (%.1f cm) from the side wall x = %.2f in and %.2f in (%.1f cm) from "
                + "that wall.", fieldIn, end, red[0], red[0] * 2.54, fieldIn, red[1], red[1] * 2.54);
    }

    /** A field pose in inches and cm, heading in [0, 360). */
    public static String describe(double xIn, double yIn, double hDeg) {
        double h = ((hDeg % 360.0) + 360.0) % 360.0;
        return String.format(Locale.US, "x %.2f in (%.1f cm), y %.2f in (%.1f cm), h %.1f deg",
                xIn, xIn * 2.54, yIn, yIn * 2.54, h);
    }
}
