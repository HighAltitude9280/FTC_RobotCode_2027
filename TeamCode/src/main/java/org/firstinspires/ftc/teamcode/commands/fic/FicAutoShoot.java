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
 *  - ALIGN: of our alliance's 8 CELL tags (4 under each CELL), the raised CELL is the one whose tags in view sit
 *    lower in the image: mean ty under {@link #RAISED_TY_DEG} (both CELLs can show tags, so counting them picks the
 *    wrong one). The aim error is the mean, over that CELL's tags in view, of tx minus the tag's tx with the robot
 *    aimed ({@link #aimTxDeg(int)}), so it does not jump when a tag enters or leaves the image. The robot turns in
 *    place until the error is within {@link #TX_TOL_DEG} for {@link #ALIGNED_S}, or {@link #ALIGN_MAX_S} passes.
 *    Without a raised CELL's calibrated tag in view it does not turn and goes on: the driver aimed by hand.
 *  - SPINUP: the flywheel (set at the start) holds {@link #RPM} within its tolerance for {@link #SETTLE_S}, at most
 *    {@link #SPINUP_MAX_S}.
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
     * tx of each CELL tag (ids 30-45) with the robot at the AUTO's shot pose for that CELL, NaN where the tag is not in
     * view there [twin, read with FicAutoShootTest: CELL A at FicThreeTipAuto.SHOOT_SECOND (30, 113.9, 135) and CELL B
     * at SHOOT_FIRST (19.1, 32.7, 210), RED Pedro; 36 and 43 are hidden at A and interpolated from their neighbours].
     * To measure on the robot the same way (Kanban 4.4). The camera is off the shooter's axis, so the right tx drifts
     * with distance: these are for ~1.0-1.1 m.
     */
    public static final double[] AIM_TX_DEG = {
            Double.NaN, Double.NaN, Double.NaN, -26.4,   // 30-33 red B
            13.2, 9.5, 5.8, 2.1,                        // 34-37 red A
            -26.4, Double.NaN, Double.NaN, Double.NaN,   // 38-41 blue B
            1.9, 5.6, 9.4, 13.6};                       // 42-45 blue A
    /** A CELL is raised when its tags in view have a mean ty under this [twin at ~1 m: raised -17..-21, lowered -7..6]. */
    public static double RAISED_TY_DEG = -12.0;
    public static double TX_TOL_DEG = 1.0, TURN_KP = 0.02, TURN_MIN = 0.06, TURN_MAX = 0.35;
    /** Sign of the turn command for a positive tx error [twin: converges with +1; the camera looks out of the back]. */
    public static double TURN_SIGN = 1.0;
    public static double ALIGNED_S = 0.1, FIND_MAX_S = 0.1, ALIGN_MAX_S = 1.0, SETTLE_S = 0.15, SPINUP_MAX_S = 2.0, FEED_S = 1.0;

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

    /** Aim error (deg) in the last ALIGN update, NaN without a calibrated tag of the target CELL in view. */
    public double lastErrDeg() { return lastErr; }

    /** tx of a CELL tag with the robot aimed, NaN if not calibrated. */
    public static double aimTxDeg(int id) {
        return id >= 30 && id < 30 + AIM_TX_DEG.length ? AIM_TX_DEG[id - 30] : Double.NaN;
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
                if ((settledSince >= 0 && clock.seconds() - settledSince >= SETTLE_S) || since() >= SPINUP_MAX_S) {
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
        if (Double.isNaN(lastErr)) {                      // no raised CELL in view: keep the driver's aim
            robot.drivetrain.stop();
            if (since() >= (target == null ? FIND_MAX_S : ALIGN_MAX_S)) toSpinup();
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
        if (since() >= ALIGN_MAX_S) toSpinup();
    }

    private void toSpinup() {
        robot.drivetrain.stop();
        settledSince = -1;
        to(State.SPINUP);
    }

    /** Our CELL whose tags in view sit lowest in the image, if under RAISED_TY_DEG; null if none. */
    private int[] pickTarget() {
        double a = meanTy(tagsA), b = meanTy(tagsB);
        int[] best = Double.isNaN(b) || (!Double.isNaN(a) && a <= b) ? tagsA : tagsB;
        double ty = best == tagsA ? a : b;
        return !Double.isNaN(ty) && ty < RAISED_TY_DEG ? best : null;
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

    /** Mean of (tx - aimed tx) over the target's calibrated tags in view; NaN if none. */
    private double aimError(int[] tags) {
        double sum = 0;
        int n = 0;
        for (int id : tags) {
            if (!robot.limelight.seesTag(id)) continue;
            double err = robot.limelight.tagTxDeg(id) - aimTxDeg(id);
            if (!Double.isNaN(err)) { sum += err; n++; }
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
