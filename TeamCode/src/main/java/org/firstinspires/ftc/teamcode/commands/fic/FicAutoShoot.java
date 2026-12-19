package org.firstinspires.ftc.teamcode.commands.fic;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * AutoShoot for the Fic Bot (Kanban 3.4): while the button is held, turn the heading onto the raised CELL with the
 * Limelight and fire the 4 POLLEN in one continuous burst with the flywheel on speed control. Releasing the button
 * cancels at any point: drive stopped, gate closed, intake off (the flywheel keeps its target, so a second press is
 * ready sooner).
 *
 * Naming (14-dic): A is the CELL AutoShoot targets from the AUTO's SHOOT_SECOND and B the one from SHOOT_FIRST.
 * {@link #RED_TAGS_A} are the tags whose reading picks A, which are the tags under the OTHER CELL (manual 9.9: red
 * 34-37 on the audience side, 30-33 opposite; the twin and the AUTO's FIRST/SECOND tags agree). Seen from the robot,
 * the lowered CELL's tags sit low in the image (ty -17..-21 at ~1 m) and the raised CELL's sit near the centre (-4..6),
 * so "A's tags read low" means "the other CELL is down, A is up". The pairing is consistent, so the choice is right;
 * only the names were misleading. The raised CELL's own tags give the distance ({@link #distanceTags}).
 *
 * Steps, one {@link #update(boolean)} per loop:
 *  - ALIGN: of our alliance's 8 CELL tags (4 under each CELL), the tags that pick a CELL read low (mean ty under
 *    {@link #RAISED_TY_DEG}: they sit under the lowered CELL, see Naming); both CELLs can show tags, so counting them
 *    picks the wrong one. The target is the CELL those tags pick or, if only the other set is in view and reads high,
 *    the other one (the HIVE is a seesaw). The operator can force A or B ({@link #setCellOverride}). The aim error is the mean, over all 8 tags in view, of tx minus that tag's tx
 *    with the robot aimed at the target ({@link #aimTxDeg(boolean, int)}), so it does not jump when a tag enters or
 *    leaves the image, and the lowered CELL's tags still aim when the raised CELL's are out of the image. The robot
 *    turns in place until the error is within {@link #TX_TOL_DEG} for {@link #ALIGNED_S}. It never fires blind:
 *    without a target or a calibrated tag in view it stops and waits in ALIGN (telemetry: cell "-", error NaN) until
 *    the driver releases, and there is no time limit that skips the alignment (Tupu, 13-dic: with the robot turned
 *    away it fed with no target, and after the old 1 s limit it fed with more than 1 deg of error).
 *  - SPINUP: the flywheel (set at the start) holds {@link #RPM} within its tolerance for {@link #SETTLE_S}; it does
 *    not feed before that, however long it takes.
 *  Distance (Kanban 2.5, 14-dic), only with {@link #USE_RPM_TABLE} on: the mean ty of the raised CELL's tags gives
 *  the distance ({@link #TY_TABLE_DEG}), the distance gives the RPM ({@link #RPM_TABLE}); outside
 *  {@link #TABLE_MIN_M}..{@link #TABLE_MAX_M} it does not fire (waits in ALIGN). Off (default) it keeps {@link #RPM}.
 *  Off until the robot's eta is measured (4.2): the table comes from the twin with eta 0.50 [supuesto]. The
 *  operator's fudge scale multiplies the RPM in both cases ({@link #setFudgeScale}).
 *  - FEED: gate open and intake in for {@link #FEED_S}; then gate closed, intake off: DONE.
 *
 * Numbers marked [twin] come from the team's simulator (a sim study of 4-ball bursts: 2030 rpm from
 * ~1.0-1.1 m) and are calibrated on the robot (Kanban 4.4). The burst timing is the AUTOs' (FicThreeTipAuto).
 */
@Configurable   // Panels (16-dic): RPM, SETTLE_S, FEED_S and PREFEED_POWER tuned live on the robot (Kanban 3.4)
public class FicAutoShoot {
    public enum State { IDLE, ALIGN, SPINUP, FEED, DONE, CANCELLED }

    public static final int[] RED_TAGS_A = {34, 35, 36, 37}, RED_TAGS_B = {30, 31, 32, 33};
    public static final int[] BLUE_TAGS_A = {42, 43, 44, 45}, BLUE_TAGS_B = {38, 39, 40, 41};
    /** Front-shot target: 19 of 24 POLLEN landed at 2200 RPM in FicShotTest on Dec 17; distance was not measured. */
    public static double RPM = 2200.0;
    /** RPM by distance (Kanban 2.5) instead of {@link #RPM}. Off until eta is measured on the robot (Joaquin, 14-dic). */
    public static boolean USE_RPM_TABLE = false;
    /** Distance (m, shooter to the raised CELL) -> RPM that scores [twin: the shot-table sweep, real
     *  flywheel RPM (HOLD_RPM), physics on, eta 0.50 supuesto, bearing 225; middle of each window]. */
    public static final double[] TABLE_D_M = {0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3};
    public static final double[] RPM_TABLE = {2036, 2065, 2094, 2039, 2135, 2210, 2287};
    public static double TABLE_MIN_M = 0.7, TABLE_MAX_M = 1.3;
    /** Mean ty (deg) of the raised CELL's tags in view at each distance of {@link #TY_TABLE_D_M} [twin:
     *  the ty-by-distance sweep, the headings that face the CELL and both tag layouts;
     *  spread <= 1.7 deg per row]. To measure on the robot at the AUTO's shot poses (4.5). */
    public static final double[] TY_TABLE_D_M = {0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3};
    public static final double[] TY_TABLE_DEG = {8.95, 5.95, 3.23, 0.77, -1.44, -3.49, -5.41, -7.1};
    public enum Cell { AUTO, A, B }
    public static final double FUDGE_MIN = 0.80, FUDGE_MAX = 1.30;
    /**
     * tx of each CELL tag (ids 30-45) with the robot at the AUTO's shot pose for CELL A raised, NaN where the tag is
     * not in view there [twin, read with FicAutoShootTest at FicThreeTipAuto.SHOOT_SECOND (30, 113.9, 135), RED Pedro,
     * mean of two frames; 36 and 44 are hidden there and interpolated from their neighbours]. 17-dec: 30-33 and 42-45
     * reordered (same positions) to the field's tag order (each CELL's IDs ascend left to right seen from its mouth; field
     * acceptance checklist 1.11 and the robot's camera on a field). To measure on the robot
     * the same way (Kanban 4.4). The camera is off the shooter's axis, so these are for ~1.0-1.1 m.
     */
    public static final double[] AIM_TX_A_DEG = {
            -11.6, -8.4, -4.5, -0.7,                    // 30-33 red B (lowered)
            13.2, 9.5, 5.8, 2.1,                        // 34-37 red A
            -11.7, -8.3, -4.6, -0.6,                    // 38-41 blue B (lowered)
            13.6, 9.4, 5.6, 1.9};                       // 42-45 blue A
    /** The same for CELL B raised, at FicThreeTipAuto.SHOOT_FIRST (19.1, 32.7, 210) [twin, as AIM_TX_A_DEG]. */
    public static final double[] AIM_TX_B_DEG = {
            -26.4, Double.NaN, Double.NaN, Double.NaN,   // 30-33 red B
            -12.0, -9.8, -7.8, -6.2,                    // 34-37 red A (lowered)
            -26.4, Double.NaN, Double.NaN, Double.NaN,   // 38-41 blue B
            -12.2, -9.8, -7.7, -5.9};                   // 42-45 blue A (lowered)
    /** A CELL is raised when its tags in view have a mean ty under this [twin at ~1 m: raised -17..-21, lowered -7..6]. */
    public static double RAISED_TY_DEG = -12.0;
    public static double TX_TOL_DEG = 1.0, TURN_KP = 0.02, TURN_MIN = 0.06, TURN_MAX = 0.35;
    /** Sign of the turn command for a positive tx error [twin: converges with +1; the camera looks out of the back]. */
    public static double TURN_SIGN = 1.0;
    public static double ALIGNED_S = 0.1, SETTLE_S = 0.15;
    /** Gate open and intake in [twin: the 4th ball leaves 1.04 s after the open command (servo 0.28 s + 3 x 0.252 s);
     *  1.0 s closed the gate 0.04 s before it; 1.3 s leaves ~0.26 s of margin]. */
    public static double FEED_S = 1.4;   // 17-dec robot (Panels): with pacing it is the indexer's push time, only a fallback
    /** Kanban 3.4 lever (16-dic), off by default: indexer power during SPINUP, so the balls already press on the closed
     *  gate when it opens. 0 = off (the indexer starts with the gate). Only on the robot, and only once the gate closes
     *  reliably: it loads the gate servo. The twin feeds through the gate on a timer, so it cannot show the gain. */
    public static double PREFEED_POWER = 0.0;
    /** Time from the gate's open command to the indexer push (17-dec, robot: with both at once the 4 balls jammed the
     *  gate before it opened). The indexer is stopped meanwhile, so nothing loads the gate while it opens. Gate stroke
     *  0.15 x 270 deg = 40.5 deg [inferido span] at 0.11 s/60 deg (25-3 Speed, catalog, no load): 0.074 s full stroke,
     *  ~0.037 s to half [calculo]. Measured 17-dec on the robot: 0.05 s still jammed (drops of 857-1071 rpm, the balls
     *  pressed the half-open gate); 0.17 s fed cleanly in every burst (4/4 at 16:20). */
    public static double GATE_LEAD_S = 0.17;
    /** Outtake pulse before the gate opens (Fic, 18-dec, robot: the gate sinks under the loaded balls and does not come
     *  back; a short tap of the operator's outtake frees it). The intake runs out for this long, then the gate opens.
     *  0 = off. [supuesto: 0.25 s at IntakeIndexer.OUT_POWER; measure in the pit] */
    public static double UNJAM_PULSE_S = 0.25;
    /** Burst pacing ({@link BurstPacer}): hold the indexer when the wheel falls this far under the target (a ball is in
     *  it) and push again once it is back within PACE_RESUME_RPM, so every ball leaves at the same RPM (17-dec, robot:
     *  without it the wheel fell 2186 -> 1714 rpm over the 4 balls and they missed the CELL). The encoder reads in
     *  ~43 rpm steps at this loop, so the drop sits two steps out and the resume one step [inferido]. 0 = off. */
    public static double PACE_DROP_RPM = 90.0;
    public static double PACE_RESUME_RPM = 45.0;
    /** Balls per burst; after the last one the gate closes PACE_TAIL_S later. PACE_MAX_S caps the feed (from the push). */
    public static int BURST_BALLS = 4;
    public static double PACE_TAIL_S = 0.10, PACE_MAX_S = 3.0;

    private final FicBotContainer robot;
    private final int[] tagsA, tagsB;
    private final ElapsedTime clock = new ElapsedTime();
    private State state = State.IDLE;
    private boolean pushed = false;
    private BurstPacer pacer;
    private double pushStart;
    private boolean feeding = false;
    private boolean prefeeding = false;
    private double pulseStart = -1;       // UNJAM_PULSE_S of this shot: when it started, -1 = not yet
    private boolean pulseOver = false;
    private double stepStart, alignedSince = -1, settledSince = -1;
    private int[] target;
    private double lastErr = Double.NaN;
    private boolean useTable = USE_RPM_TABLE;
    private Cell cellOverride = Cell.AUTO;
    private double fudge = 1.0, lastDist = Double.NaN, lastRpm = Double.NaN;
    private boolean distOk = false;

    public FicAutoShoot(FicBotContainer robot, boolean blue) {
        this.robot = robot;
        this.tagsA = blue ? BLUE_TAGS_A : RED_TAGS_A;
        this.tagsB = blue ? BLUE_TAGS_B : RED_TAGS_B;
    }

    public State state() { return state; }

    /** RPM by distance on or off for this AutoShoot (starts as {@link #USE_RPM_TABLE}). */
    public void setUseRpmTable(boolean on) { useTable = on; }

    public boolean usesRpmTable() { return useTable; }

    /** The operator's CELL choice: AUTO picks it from the tags, A or B forces it. Takes effect on the next press. */
    public void setCellOverride(Cell c) { cellOverride = c == null ? Cell.AUTO : c; }

    /** The operator's fudge scale on the RPM, clamped to {@link #FUDGE_MIN}..{@link #FUDGE_MAX}. */
    public void setFudgeScale(double s) { fudge = Math.max(FUDGE_MIN, Math.min(FUDGE_MAX, s)); }

    /** Distance (m) read in the last ALIGN update with the table on, NaN if none. */
    public double lastDistanceM() { return lastDist; }

    /** The RPM AutoShoot asked for in the last update (fudge included). */
    public double lastRpm() { return lastRpm; }

    /** Linear interpolation of ys over xs (xs ascending), clamped at the ends. */
    static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) return ys[0];
        for (int i = 1; i < xs.length; i++)
            if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
        return ys[ys.length - 1];
    }

    /** Distance (m) for a mean ty of the raised CELL's tags: {@link #TY_TABLE_DEG} falls with distance. */
    static double distanceForTy(double ty) {
        int n = TY_TABLE_DEG.length;
        double[] tyAsc = new double[n], dAsc = new double[n];
        for (int i = 0; i < n; i++) { tyAsc[i] = TY_TABLE_DEG[n - 1 - i]; dAsc[i] = TY_TABLE_D_M[n - 1 - i]; }
        if (ty > tyAsc[n - 1] || ty < tyAsc[0]) return Double.NaN;      // outside what the table knows
        return interp(tyAsc, dAsc, ty);
    }

    /** RPM for a distance, NaN outside {@link #TABLE_MIN_M}..{@link #TABLE_MAX_M}. */
    public static double rpmForDistance(double d) {
        if (Double.isNaN(d) || d < TABLE_MIN_M || d > TABLE_MAX_M) return Double.NaN;
        return interp(TABLE_D_M, RPM_TABLE, d);
    }

    /** The tags under the raised CELL when aiming at `target` (see Naming: they are the other set). */
    private int[] distanceTags(int[] target) { return target == tagsA ? tagsB : tagsA; }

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
                lastRpm = RPM * fudge;
                robot.shooter.setTargetRPM(lastRpm);
                target = null;
                lastDist = Double.NaN;
                distOk = false;
                to(State.ALIGN);
                // fall through: align in the same loop
            case ALIGN:
                align();
                break;
            case SPINUP:
                if (pulseStart >= 0 && !pulseOver && clock.seconds() - pulseStart >= UNJAM_PULSE_S) {
                    robot.intake.stop();          // the pulse ends even if the wheel left its speed meanwhile
                    pulseOver = true;
                }
                if (PREFEED_POWER > 0.0 && !prefeeding) {
                    robot.hardware.intakeIndexer.setIntakeMotorPower(PREFEED_POWER);
                    prefeeding = true;
                }
                if (robot.shooter.isAtTargetRPM()) {
                    if (settledSince < 0) settledSince = clock.seconds();
                } else settledSince = -1;
                if (settledSince >= 0 && clock.seconds() - settledSince >= SETTLE_S) {
                    if (UNJAM_PULSE_S > 0.0 && pulseStart < 0) {      // the pulse first, then the gate
                        robot.intake.intakeOut();
                        prefeeding = false;
                        pulseStart = clock.seconds();
                    }
                    if (pulseStart >= 0 && clock.seconds() - pulseStart < UNJAM_PULSE_S) break;
                    robot.gate.open();
                    robot.intake.stop();                  // nothing loads the gate while it opens
                    pushed = false;
                    feeding = false;
                    pacer = new BurstPacer();
                    to(State.FEED);
                }
                break;
            case FEED:
                if (!pushed) {
                    if (since() < GATE_LEAD_S) break;
                    pushed = true;
                    pushStart = clock.seconds();
                }
                double t = clock.seconds() - pushStart;
                boolean push = pacer.update(t, robot.shooter.getRPMError());
                if (pacer.done(t)) {
                    robot.gate.close();
                    robot.intake.stop();
                    to(State.DONE);
                } else if (push != feeding) {
                    if (push) robot.intake.intakeIn(); else robot.intake.stop();
                    feeding = push;
                }
                break;
            default:
                break;     // DONE or CANCELLED: wait for the release
        }
        return state;
    }

    private void align() {
        if (target == null) target = cellOverride == Cell.A ? tagsA : cellOverride == Cell.B ? tagsB : pickTarget();
        lastErr = target == null ? Double.NaN : aimError(target);
        if (Double.isNaN(lastErr)) {                      // no target or no calibrated tag in view: never fire blind
            robot.drivetrain.stop();
            alignedSince = -1;
            return;
        }
        if (useTable) {                                   // RPM by distance; out of the table's range it does not fire
            double ty = meanTy(distanceTags(target));
            if (!Double.isNaN(ty)) lastDist = distanceForTy(ty);
            double rpm = rpmForDistance(lastDist);
            distOk = !Double.isNaN(rpm);                  // it keeps turning; it only does not go on to fire
            if (distOk) {
                lastRpm = rpm * fudge;
                robot.shooter.setTargetRPM(lastRpm);
            }
        }
        if (Math.abs(lastErr) <= TX_TOL_DEG) {
            robot.drivetrain.stop();
            if (alignedSince < 0) alignedSince = clock.seconds();
            if (clock.seconds() - alignedSince >= ALIGNED_S && (!useTable || distOk)) { toSpinup(); return; }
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
        pulseStart = -1;
        pulseOver = false;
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
        prefeeding = false;
        state = s;
        stepStart = clock.seconds();
        alignedSince = -1;
    }

    private double since() {
        return clock.seconds() - stepStart;
    }
}
