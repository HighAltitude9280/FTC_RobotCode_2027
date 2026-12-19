package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Heading PD for the TeleOp's LT (Tupu, 19-dec): give it a heading, it returns the drivetrain's turn power (positive =
 * clockwise, Drivetrain's convention) to reach and hold it. Angles in radians, Pedro's convention (CCW positive).
 * Outside TOL_DEG the power is at least MIN_POWER, so the last degrees do not stall on friction; inside it the D term
 * alone brakes. Gains in Panels; tune them with Fic Turn PID Test.
 */
@Configurable
public final class FicHeadingPid {
    /** Power per radian of error, per rad/s of turn rate [supuesto: tuned in the twin, 19-dec; re-tune on the robot]. */
    public static double KP = 2.5, KD = 0.16;
    /** Least power outside the tolerance, most power ever. */
    public static double MIN_POWER = 0.06, MAX_POWER = 0.6;
    /** On target within this (degrees). The LT fires after ALIGNED_S inside it. */
    public static double TOL_DEG = 1.5;
    public static double ALIGNED_S = 0.1;

    private double lastError = Double.NaN;

    /** Signed error target - heading, wrapped to (-pi, pi]. */
    public static double error(double targetRad, double headingRad) {
        double e = targetRad - headingRad;
        return Math.atan2(Math.sin(e), Math.cos(e));
    }

    /** Turn power toward {@code targetRad}. {@code omega}: turn rate, rad/s, CCW positive. */
    public double update(double targetRad, double headingRad, double omega) {
        double e = error(targetRad, headingRad);
        lastError = e;
        double ccw = KP * e - KD * omega;                 // CCW power
        boolean on = Math.abs(Math.toDegrees(e)) <= TOL_DEG;
        if (!on && Math.abs(ccw) < MIN_POWER && Math.signum(ccw) == Math.signum(e)) ccw = Math.copySign(MIN_POWER, e);
        ccw = Math.max(-MAX_POWER, Math.min(MAX_POWER, ccw));
        return -ccw;                                      // Drivetrain: positive rotates clockwise
    }

    /** The error of the last update, degrees (NaN before the first). */
    public double lastErrorDeg() {
        return Math.toDegrees(lastError);
    }
}
