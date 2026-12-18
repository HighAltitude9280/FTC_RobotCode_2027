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
    private static long savedAtNs = 0L;

    private FicHeadingHandoff() {}

    /** Called by the AUTO every loop with the follower's heading (Pedro frame, radians). */
    public static void save(double fieldHeadingRad) {
        headingRad = fieldHeadingRad;
        savedAtNs = System.nanoTime();
    }

    /**
     * Takes the saved heading once and returns the field-centric offset for this alliance (radians): the angle from
     * the drivers' "forward" to the robot's heading at TeleOp init. NaN if there is none, or it is too old.
     */
    public static double takeOffset(boolean blue) {
        double h = headingRad;
        boolean fresh = !Double.isNaN(h) && (System.nanoTime() - savedAtNs) / 1e9 <= MAX_AGE_S;
        headingRad = Double.NaN;
        if (!fresh) return Double.NaN;
        double forward = blue ? Math.PI : 0.0;
        return Math.atan2(Math.sin(h - forward), Math.cos(h - forward));
    }
}
