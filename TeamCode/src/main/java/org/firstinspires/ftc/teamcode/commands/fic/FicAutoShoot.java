package org.firstinspires.ftc.teamcode.commands.fic;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * AutoShoot for the Fic Bot (Kanban 3.4): while the button is held, turn the heading onto the raised CELL with the
 * Limelight and fire the 4 POLLEN in one continuous burst with the flywheel on speed control. Releasing the button
 * cancels at any point: drive stopped, gate closed, intake off (the flywheel keeps its target, so a second press is
 * ready sooner).
 *
 * Steps, one {@link #update(boolean)} per loop:
 *  - ALIGN: of our alliance's 8 CELL tags (4 under each CELL), the raised CELL's tags sit low in the image (mean ty
 *    under {@link #RAISED_TY_DEG}) and the lowered CELL's sit high; both CELLs can show tags, so counting them picks
 *    the wrong one. The target is the CELL whose tags read raised or, if only the lowered CELL's tags are in view, the
 *    other one (the HIVE is a seesaw). The aim error is the mean, over all 8 tags in view, of tx minus that tag's tx
 *    with the robot aimed at the target ({@link #aimTxDeg(boolean, int)}), so it does not jump when a tag enters or
 *    leaves the image, and the lowered CELL's tags still aim when the raised CELL's are out of the image. The robot
 *    turns in place until the error is within {@link #TX_TOL_DEG} for {@link #ALIGNED_S}. It never fires blind:
 *    without a target or a calibrated tag in view it stops and waits in ALIGN (telemetry: cell "-", error NaN) until
 *    the driver releases, and there is no time limit that skips the alignment (Tupu, 13-dic: with the robot turned
 *    away it fed with no target, and after the old 1 s limit it fed with more than 1 deg of error).
 *  - SPINUP: the flywheel (set at the start) holds {@link #RPM} within its tolerance for {@link #SETTLE_S}; it does
 *    not feed before that, however long it takes.
 *  Not gated yet: the distance. RPM is one value for ~1.0-1.1 m; from elsewhere the burst misses (AutoShootAndMove
 *  or an RPM-by-distance table, Kanban 2.5, is what fixes that).
 *  - FEED: gate open and intake in for {@link #FEED_S}; then gate closed, intake off: DONE.
 *
 * Numbers marked [twin] come from the team's simulator (a sim study of 4-ball bursts: 2030 rpm from
 * ~1.0-1.1 m) and are calibrated on the robot (Kanban 4.4). The burst timing is the AUTOs' (FicThreeTipAuto).
 */
public class FicAutoShoot {
    public enum State { IDLE, ALIGN, SPINUP, FEED, DONE, CANCELLED }

    public static final int[] RED_TAGS_A = {34, 35, 36, 37}, RED_TAGS_B = {30, 31, 32, 33};
    public static final int[] BLUE_TAGS_A = {42, 43, 44, 45}, BLUE_TAGS_B = {38, 39, 40, 41};
    /** Burst RPM [twin: one RPM for both CELLs from ~1.0-1.1 m, the AUTO's]. */
    public static double RPM = 2030.0;
    /**
     * tx of each CELL tag (ids 30-45) with the robot at the AUTO's shot pose for CELL A raised, NaN where the tag is
     * not in view there [twin, read with FicAutoShootTest at FicThreeTipAuto.SHOOT_SECOND (30, 113.9, 135), RED Pedro,
     * mean of two frames; 36 and 43 are hidden there and interpolated from their neighbours]. To measure on the robot
     * the same way (Kanban 4.4). The camera is off the shooter's axis, so these are for ~1.0-1.1 m.
     */
    public static final double[] AIM_TX_A_DEG = {
            -0.7, -4.5, -8.4, -11.6,                    // 30-33 red B (lowered)
            13.2, 9.5, 5.8, 2.1,                        // 34-37 red A
            -11.7, -8.3, -4.6, -0.6,                    // 38-41 blue B (lowered)
            1.9, 5.6, 9.4, 13.6};                       // 42-45 blue A
    /** The same for CELL B raised, at FicThreeTipAuto.SHOOT_FIRST (19.1, 32.7, 210) [twin, as AIM_TX_A_DEG]. */
    public static final double[] AIM_TX_B_DEG = {
            Double.NaN, Double.NaN, Double.NaN, -26.4,   // 30-33 red B
            -12.0, -9.8, -7.8, -6.2,                    // 34-37 red A (lowered)
            -26.4, Double.NaN, Double.NaN, Double.NaN,   // 38-41 blue B
            -5.9, -7.7, -9.8, -12.2};                   // 42-45 blue A (lowered)
    /** A CELL is raised when its tags in view have a mean ty under this [twin at ~1 m: raised -17..-21, lowered -7..6]. */
    public static double RAISED_TY_DEG = -12.0;
    public static double TX_TOL_DEG = 1.0, TURN_KP = 0.02, TURN_MIN = 0.06, TURN_MAX = 0.35;
    /** Sign of the turn command for a positive tx error [twin: converges with +1; the camera looks out of the back]. */
    public static double TURN_SIGN = 1.0;
    public static double ALIGNED_S = 0.1, SETTLE_S = 0.15;
    /** Gate open and intake in [twin: the 4th ball leaves 1.04 s after the open command (servo 0.28 s + 3 x 0.252 s);
     *  1.0 s closed the gate 0.04 s before it; 1.3 s leaves ~0.26 s of margin]. */
    public static double FEED_S = 1.3;

    private final FicBotContainer robot;
    private final int[] tagsA, tagsB;
    private final ElapsedTime clock = new ElapsedTime();
    private State state = State.IDLE;
    private double stepStart, alignedSince = -1, settledSince = -1;
    private int[] target;
    private double lastErr = Double.NaN;

    public FicAutoShoot(FicBotContainer robot, boolean blue) {
        this.robot = robot;
        this.tagsA = blue ? BLUE_TAGS_A : RED_TAGS_A;
        this.tagsB = blue ? BLUE_TAGS_B : RED_TAGS_B;
    }

    public State state() { return state; }

    /** Aim error (deg) in the last ALIGN update, NaN without a calibrated tag in view. */
    public double lastErrDeg() { return lastErr; }

    /** Target CELL of the last shot: "A", "B" or "-" if none was found. */
    public String targetCell() { return target == null ? "-" : target == tagsA ? "A" : "B"; }

    /** tx of a CELL tag with the robot aimed at CELL A (or B), NaN if not calibrated. */
    public static double aimTxDeg(boolean cellA, int id) {
        double[] t = cellA ? AIM_TX_A_DEG : AIM_TX_B_DEG;
        return id >= 30 && id < 30 + t.length ? t[id - 30] : Double.NaN;
    }

    /** Call every loop with whether the button is held. A press from IDLE, DONE or CANCELLED starts a new shot. */
    public State update(boolean held) {
        if (!held) {
            if (state == State.ALIGN || state == State.SPINUP || state == State.FEED) cancel();
            else if (state == State.DONE || state == State.CANCELLED) state = State.IDLE;
            return state;
        }
        switch (state) {
            case IDLE:
                robot.shooter.setTargetRPM(RPM);
                target = null;
                to(State.ALIGN);
                // fall through: align in the same loop
            case ALIGN:
                align();
                break;
            case SPINUP:
                if (robot.shooter.isAtTargetRPM()) {
                    if (settledSince < 0) settledSince = clock.seconds();
                } else settledSince = -1;
                if (settledSince >= 0 && clock.seconds() - settledSince >= SETTLE_S) {
                    robot.gate.open();
                    robot.intake.intakeIn();
                    to(State.FEED);
                }
                break;
            case FEED:
                if (since() >= FEED_S) {
                    robot.gate.close();
                    robot.intake.stop();
                    to(State.DONE);
                }
                break;
            default:
                break;     // DONE or CANCELLED: wait for the release
        }
        return state;
    }

    private void align() {
        if (target == null) target = pickTarget();
        lastErr = target == null ? Double.NaN : aimError(target);
        if (Double.isNaN(lastErr)) {                      // no target or no calibrated tag in view: never fire blind
            robot.drivetrain.stop();
            alignedSince = -1;
            return;
        }
        if (Math.abs(lastErr) <= TX_TOL_DEG) {
            robot.drivetrain.stop();
            if (alignedSince < 0) alignedSince = clock.seconds();
            if (clock.seconds() - alignedSince >= ALIGNED_S) { toSpinup(); return; }
        } else {
            alignedSince = -1;
            double turn = TURN_SIGN * TURN_KP * lastErr;
            turn = Math.copySign(Math.min(TURN_MAX, Math.max(TURN_MIN, Math.abs(turn))), turn);
            robot.drivetrain.driveRobotCentric(0.0, 0.0, turn);
        }
    }

    private void toSpinup() {
        robot.drivetrain.stop();
        settledSince = -1;
        to(State.SPINUP);
    }

    /** The raised CELL: the one whose tags read raised, else the other of the one whose tags read lowered. */
    private int[] pickTarget() {
        double a = meanTy(tagsA), b = meanTy(tagsB);
        if (!Double.isNaN(a) && a < RAISED_TY_DEG && (Double.isNaN(b) || a <= b)) return tagsA;
        if (!Double.isNaN(b) && b < RAISED_TY_DEG) return tagsB;
        if (!Double.isNaN(a)) return tagsB;        // only A's tags, and they read lowered
        if (!Double.isNaN(b)) return tagsA;
        return null;
    }

    private double meanTy(int[] tags) {
        double sum = 0;
        int n = 0;
        for (int id : tags) {
            if (!robot.limelight.seesTag(id)) continue;
            double ty = robot.limelight.tagTyDeg(id);
            if (!Double.isNaN(ty)) { sum += ty; n++; }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** Mean of (tx - aimed tx) over our 8 tags in view, aimed at the target; NaN if none is calibrated. */
    private double aimError(int[] target) {
        boolean cellA = target == tagsA;
        double sum = 0;
        int n = 0;
        for (int[] tags : new int[][]{tagsA, tagsB}) {
            for (int id : tags) {
                if (!robot.limelight.seesTag(id)) continue;
                double err = robot.limelight.tagTxDeg(id) - aimTxDeg(cellA, id);
                if (!Double.isNaN(err)) { sum += err; n++; }
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    private void cancel() {
        robot.drivetrain.stop();
        robot.gate.close();
        robot.intake.stop();
        state = State.CANCELLED;
    }

    private void to(State s) {
        state = s;
        stepStart = clock.seconds();
        alignedSince = -1;
    }

    private double since() {
        return clock.seconds() - stepStart;
    }
}
