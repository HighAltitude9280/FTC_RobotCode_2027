package org.firstinspires.ftc.teamcode.commands.fic;

/**
 * Paces the indexer during a burst so every ball meets the flywheel at the same RPM.
 *
 * <p>17-dec, robot: with the indexer on for the whole burst the wheel fell 2186 -> 1929 -> 1886 -> 1714 rpm from ball
 * to ball (the controller never got back between balls, 0.21-0.27 s apart) and the balls missed the CELL. Here the
 * indexer pushes while the wheel is on speed, holds as soon as a ball pulls the wheel more than
 * {@link FicAutoShoot#PACE_DROP_RPM} under the target (that ball is in the wheel), and pushes again once the wheel is
 * back within {@link FicAutoShoot#PACE_RESUME_RPM}. The burst ends after {@link FicAutoShoot#BURST_BALLS} balls plus
 * {@link FicAutoShoot#PACE_TAIL_S}, after {@link FicAutoShoot#FEED_S} of pushing (fewer balls loaded), or at
 * {@link FicAutoShoot#PACE_MAX_S}. With PACE_DROP_RPM = 0 it pushes the whole FEED_S, as before.
 *
 * <p>Pure logic, so the shot test and AutoShoot share it: the caller drives the indexer from {@link #update}.
 */
public final class BurstPacer {
    private boolean pushing = true;
    private int balls = 0;
    private double pushTime = 0.0, lastT = Double.NaN, lastBallAt = Double.NaN;

    /**
     * @param t     seconds since the indexer push started
     * @param error target RPM minus measured RPM (positive = wheel slow)
     * @return whether the indexer should push now
     */
    public boolean update(double t, double error) {
        double dt = Double.isNaN(lastT) ? 0.0 : t - lastT;
        lastT = t;
        if (pushing) pushTime += dt;
        if (FicAutoShoot.PACE_DROP_RPM <= 0.0) return true;
        if (pushing && error > FicAutoShoot.PACE_DROP_RPM) {
            pushing = false;                          // a ball is in the wheel: hold the next one back
            balls++;
            lastBallAt = t;
        } else if (!pushing && error <= FicAutoShoot.PACE_RESUME_RPM && balls < FicAutoShoot.BURST_BALLS) {
            pushing = true;                           // wheel back on speed: send the next ball
        }
        return pushing;
    }

    public boolean done(double t) {
        if (pushTime >= FicAutoShoot.FEED_S || t >= FicAutoShoot.PACE_MAX_S) return true;
        return FicAutoShoot.PACE_DROP_RPM > 0.0 && balls >= FicAutoShoot.BURST_BALLS
                && t - lastBallAt >= FicAutoShoot.PACE_TAIL_S;
    }

    /** Balls seen in the wheel so far (RPM drops while pushing). */
    public int balls() { return balls; }

    public boolean pushing() { return pushing; }
}
