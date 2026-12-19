package org.firstinspires.ftc.teamcode.robot;

/**
 * Carries the robot's field heading from the AUTO to the TeleOp, so field-centric "forward" points away from the
 * drivers' wall without pressing reset. The Robot Controller app runs every OpMode in one process, so a static field
 * survives from one OpMode to the next.
 *
 * <p>The AUTO saves the follower's heading every loop (the 30 s stop can end it anywhere). The TeleOp takes it once at
 * init: its IMU is zeroed there, at that same physical heading (the robot is not touched between the two). An old
 * value (an AUTO run long before, or no AUTO) is ignored and the TeleOp keeps "forward = where the robot faced at
 * init", as before.
 *
 * <p>Pedro frame of the team's AUTOs: x = 0 is the red ALLIANCE AREA's wall, x = 144 in the blue one [inferido: the
 * LOADING ZONE, which touches its ALLIANCE AREA, lies against x = 0 for red in the twin's field, and manual 9.5 puts
 * red on the audience's left]. So the drivers' "forward" is heading 0 for red and 180 deg for blue.
 */
public final class FicHeadingHandoff {
    /** A saved heading older than this at TeleOp init is ignored (AUTO end, transition and init take well under it). */
    public static double MAX_AGE_S = 120.0;

    private static double headingRad = Double.NaN;
    private static double xIn = Double.NaN, yIn = Double.NaN;
    private static long savedAtNs = 0L;
    private static boolean blue = false;

    private FicHeadingHandoff() {}

    /** Called by the AUTO every loop with the follower's heading (Pedro frame, radians) and its alliance. */
    public static void save(double fieldHeadingRad, boolean blueAlliance) {
        headingRad = fieldHeadingRad;
        blue = blueAlliance;
        savedAtNs = System.nanoTime();
    }

    /** The AUTO's (or TeleOp's) field position too (Pedro inches, red frame), for the TeleOp's LT CELL by quadrant. */
    public static void save(double x, double y, double fieldHeadingRad, boolean blueAlliance) {
        save(fieldHeadingRad, blueAlliance);
        xIn = x;
        yIn = y;
    }

    /** The saved pose {x, y, heading} (Pedro inches/radians, red frame), or null if none is fresh. Read it before
     *  {@link #takeOffset()}, which consumes the heading. */
    public static double[] pose() {
        return fresh() && !Double.isNaN(xIn) ? new double[]{xIn, yIn, headingRad} : null;
    }

    /** Called by the TeleOp every loop with its field-centric heading (drivers' frame), so a re-INIT keeps it. */
    public static void saveDriverFrame(double driverHeadingRad, boolean blueAlliance) {
        save(driverHeadingRad + forward(blueAlliance), blueAlliance);
    }

    /** The alliance saved with the heading (the drivers' wall the offset refers to). */
    public static boolean savedBlue() {
        return blue;
    }

    /** Whether there is a heading younger than {@link #MAX_AGE_S}. */
    public static boolean fresh() {
        return !Double.isNaN(headingRad) && (System.nanoTime() - savedAtNs) / 1e9 <= MAX_AGE_S;
    }

    private static double forward(boolean blueAlliance) {
        return blueAlliance ? Math.PI : 0.0;
    }

    /**
     * Takes the saved heading once and returns the field-centric offset (radians): the angle from the drivers'
     * "forward" (of the saved alliance) to the robot's heading at TeleOp init. NaN if there is none, or it is too old.
     */
    public static double takeOffset() {
        boolean ok = fresh();
        double h = headingRad;
        headingRad = Double.NaN;
        if (!ok) return Double.NaN;
        double f = forward(blue);
        return Math.atan2(Math.sin(h - f), Math.cos(h - f));
    }
}
