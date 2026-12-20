package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;

/**
 * Competition QUALIS AUTO (Joaquin, 18-dec, after the event's first day): the first volley from where the TeleOp shoots,
 * then both FLOWERs into the second CELL.
 *
 * <ol>
 *   <li>START = the first volley's pose ({@link #WALL_START}): square against the audience wall, intake (front)
 *       touching it, centred on the HIVE; the shooter faces the first CELL ~41 in away. The pre-loads go from there at
 *       RPM_FIRST (2160, the TeleOp's wall shot): TIP 1.</li>
 *   <li>Side FLOWER, then the volley at the second CELL from SHOOT_SECOND at {@link #SECOND_RPM} (4 of 8).</li>
 *   <li>Far FLOWER, then the second volley at the second CELL (TIP 2) from SHOOT_SECOND. A far-wall variant
 *       ({@link #FAR_WALL}, when it still leaves time to PARK) is behind {@link #SHOT3_FAR_WALL}, off: it missed more
 *       in the twin.</li>
 *   <li>PARK in the middle of the LOADING ZONE's depth; which end is chosen in init, since in QUALIS the partner may park
 *       in the same zone.</li>
 * </ol>
 *
 * Init (gamepad1): dpad down = we PARK at the BOTTOM end (toward the audience), dpad up = TOP end, dpad left = centre
 * (no partner in the zone); back = field correction.
 */
public abstract class FicThreeTipAutoPared extends FicThreeTipAuto {
    /** The first volley's pose and START (RED Pedro inches): x on the HIVE's centre line (57.8 in, twin geometry), y half
     *  the robot's length (16.92 in / 2) from the audience wall. Legal start (G304): our half, touching our wall, not in a
     *  FLOWER nor the LOADING ZONE. */
    static final double[] WALL_START = {57.8, 8.46, 270.0};
    /** The third volley's pose, toward the far wall facing the second CELL, centred on the HIVE. Not against the wall:
     *  at y 132.2 a corner (heading 86.9) reached the wall, Pedro pushed into it and the robot slid sideways, and the
     *  only x that clears both the far FLOWER (x <= 49.6) and the centre line (70.6) leaves ~2 in a side; blue crossed
     *  the centre line in 4 of 10 runs (twin, 19-dec, G402). At y 127.0 the robot's top (135.5) passes under the FLOWER's
     *  base (y >= 136.2), so x stays on the HIVE's 57.8 with 4.4 in to the centre line. 35 in to the mouth. */
    static final double[] FAR_WALL = {60.0, 128.5, 86.6};
    /* Tupu, 19-dec: "won't it hit the FLOWER?" At x 58.6 it did, by geometry: the far FLOWER's base is x 43.9-50.5,
     * y 135.3-141.9 (sim manifest: centre (47.2, 138.6), half 3.33 in) and the robot (CAD 429.8 x 425 mm: half width
     * 8.37 in, front 8.72 in) reached x 50.2 and y 137.2 there - the "blocked at 128.4" runs. x 60.0 leaves 1.1 in to
     * the base and 2.2 in to the centre line (70.6); heading 86.6 aims the shooter at the mouth (57.8, 91.7). It comes
     * in straight up from FAR_WALL_ENTRY, below the base, so the diagonal leg does not cut the base's corner. */
    static final double[] FAR_WALL_ENTRY = {60.0, 116.0, 86.6};
    /** Where the climb to FAR_WALL leaves the lane: low enough that the robot (8.4 in to each side) clears a partner parked
     *  at the TOP end of the LOADING ZONE (from y ~110). */
    static final double[] FAR_WALL_LANE_EXIT = {LANE_X_IN, 100.0, 90.0};
    /* Tupu, 19-dec: the third volley at the same distance as the first (~41 in from the wall to the CELL's mouth).
     * Mouth of the second CELL at (57.8, 91.7) [mirror of the first's ~49.5 through the field centre]. x 58.6: at 60.1 (the
     * gap's middle) blue crossed the centre line in 3 of 5 twin runs (G402); 58.6 leaves 0.5 in to the far FLOWER (x <= 49.6)
     * and 3.5 in to the centre line (70.6); heading 88.9 aims the shooter at the mouth; y 131.0 keeps the corner 1.5 in off
     * the wall: 39.3 in to the mouth, 1.7 in short of the first volley's. At 132.0 (0.5 in) the robot stuck on the way in
     * (twin, 19-dec: a 9 s third volley in 2 of 5 red runs, no PARK). With the pala the far FLOWER ends nearer: at
     * 131.0 red still stopped at y 128.4 (blocked) and waited the 4 s aim limit, so the pose is 128.5 (~36.8 in to the
     * mouth; heading 88.7 aims at it): the closest the robot reaches after the pala pull. */
    /** Volley 2 also from FAR_WALL instead of SHOOT_SECOND (twin, 19-dec, 20 seeds: red 1/20 with 2 TIPs, its 4 balls
     *  out; off). */
    static final boolean SHOT2_FAR_WALL = false;
    /** Flywheel target of this route's volleys at the second CELL from SHOOT_SECOND [twin, 19-dec, 30-50 seeds a
     *  side: at 2200 the balls that miss go long, 3.0 % of them; at 2160-2180, 0.4 %; at 2140 they go short]. 2170 also
     *  fits the TeleOp's 2160 from the wall (robot) at the same ~41 in. */
    static final double SECOND_RPM = 2170.0;
    /** Flywheel target from FAR_WALL [twin, 19-dec: 2200-2260 all miss 2.8-12 %, short and long; the pose, not the
     *  number]. */
    static final double FAR_WALL_RPM = 2160.0;   // the first volley's RPM_FIRST: same distance (Tupu, 19-dec)
    /** The third volley from FAR_WALL when it fits (Joaquin's choice) or always from SHOOT_SECOND. Off: in the twin
     *  (19-dec, 50 seeds a side) the far wall made >= 2 TIPs in 86 % / 78 % (red / blue) of the runs, SHOOT_SECOND at
     *  SECOND_RPM in 88 % / 94 %; the 35 in shot from the far wall scatters both short and long. */
    /** Two volleys (pre-loads, side FLOWER) then PARK, no far FLOWER (Tupu, 19-dec). */
    static final boolean TWO_VOLLEYS = true;
    static final boolean SHOT3_FAR_WALL = true;   // Tupu, 19-dec: the third volley from the wall, like the first

    /** Our PARK end defaults to the BOTTOM (toward the audience; Tupu, 19-dec): partner TOP. Dpad up/left in init
     *  still pick TOP / CENTRE. */
    { partner = Partner.TOP; }

    /** Extra time the far-wall volley must leave before PARK [twin, 19-dec: with the pala's pulls, 2 of 5 red runs
     *  shot from the far wall and ended ~8 in short of the PARK at 30 s: the volley took 9 s from 19.7 s; 1.5 s did
     *  not change the choice]. */
    static final double FAR_WALL_MARGIN_S = 1.5;

    /** The Garden AUTOs' BOTTOM PARK as low as it can go (Tupu, 19-dec): PARK only needs the robot at least partially
     *  in the LOADING ZONE (manual TU13 10.5.4, the twin scores overlap). Zone from y 94.5 in; the robot (8.37 in from
     *  centre to side at heading 180) keeps ~6 in in the zone, for the ~5 in of odometry drift by the end (twin). */
    static final double PARK_Y_BOTTOM_LOW = 92.5;

    /** True in the Garden AUTOs (Pared Garden, Garden Park): their BOTTOM PARK is PARK_Y_BOTTOM_LOW. */
    protected boolean lowBottomPark() { return false; }

    @Override
    protected double[] parkPose() {
        double[] g = super.parkPose();
        if (lowBottomPark() && partner == Partner.TOP) g[1] = PARK_Y_BOTTOM_LOW;
        return g;
    }

    /** True until the pre-load volley: the first CELL is aimed from START. */
    protected boolean fromWall = true;
    /** True while the third volley goes from FAR_WALL. */
    protected boolean farWallShot = false;

    @Override
    protected String routeName() { return "Pared"; }

    @Override
    protected double[] startPose() {
        return FicStartCorrection.correct(WALL_START);
    }

    @Override
    protected double[] aimFor(boolean first) {
        if (first && fromWall) return startPose();
        if (!first && farWallShot) return FAR_WALL;
        return super.aimFor(first);
    }

    @Override
    protected double volleyRpm(double[] aim, boolean first) {
        if (!first && aim == FAR_WALL) return FAR_WALL_RPM;
        if (!first) return SECOND_RPM;
        return super.volleyRpm(aim, first);
    }

    @Override
    protected void readSelection() {
        // Our own PARK end, said as where WE go: the base class takes where the partner starts (the other end).
        if (gamepad1.dpad_down) partner = Partner.TOP;        // partner at the top end -> we park at the bottom
        if (gamepad1.dpad_up) partner = Partner.BOTTOM;
        if (gamepad1.dpad_left) partner = Partner.NONE;
        if (gamepad1.back && !lastBack) FicStartCorrection.next();
        lastBack = gamepad1.back;
        mode = Mode.QUALIS;
    }

    /** The qualis AUTO always lowers the pala at its FLOWER pulls (Tupu, 19-dec), whatever Scoop.USE_IN_AUTO says;
     *  the No Flower OpModes still override this to false. */
    @Override
    protected boolean usesScoop() {
        return !chassisOnly;
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine("Pared QUALIS: dpad down/up/left = WE park BOTTOM/TOP/CENTRE; back = field");
        telemetry.addData("park", parkName() + String.format(" (y %.1f in)", parkPose()[1]));
        startTelemetry();
    }

    @Override
    protected void startTelemetry() {
        telemetry.addData("field", FicStartCorrection.summary());
        Pose s = pose(WALL_START);
        telemetry.addData("START " + (isBlue() ? "BLUE" : "RED"),
                FicStartCorrection.describe(s.x(), s.y(), Math.toDegrees(s.heading())));
        telemetry.addLine(FicStartCorrection.placement(isBlue(), WALL_START, 2 * FIELD_CENTER_IN));
        telemetry.addLine(FicStartCorrection.FRAME);
    }

    private String parkName() {
        return partner == Partner.TOP ? "BOTTOM" : partner == Partner.BOTTOM ? "TOP" : "CENTRE";
    }

    @Override
    protected void extraTelemetry() {
        telemetry.addData("park", parkName());
        telemetry.addData("shot3", farWallShot ? "far wall" : "side");
    }

    @Override
    protected void route() {
        segment("shoot 1");
        shootAt(true, 2.0);
        // Tupu, 19-dec (robot, qualis): every volley from the walls, never the angled SHOOT_FIRST/SHOOT_SECOND, where
        // the robot got in other teams' way: the first CELL from START, the second from FAR_WALL. No time for that
        // volley and the PARK after it: straight to PARK.

        if (!inTime(beforeFlower(FLOWER_SIDE), pullSeconds(), FLOWER_SIDE, false)) return;
        segment("side flower");
        pull(FLOWER_SIDE);
        segment("shoot 2");
        if (!wallVolley(2.5)) return;
        // Tupu, 19-dec (qualis): two volleys, then PARK. The far FLOWER pull put the robot among our partners' AUTOs.
        if (TWO_VOLLEYS) return;

        if (!inTime(beforeFlower(FLOWER_FAR), pullSeconds(), FLOWER_FAR, false)) return;
        segment("far flower");
        pull(FLOWER_FAR);
        // Back straight out of the base before turning toward the second CELL.
        drive(pose(beforeFlower(FLOWER_FAR)), 1.5);
        segment("shoot 3");
        wallVolley(3.0);
    }

    /** Pared Garden (Tupu, 19-dec, no pala): the pre-loads from START, the GARDEN's 4 POLLEN along the audience wall
     *  (one straight pass, then zig-zag bumps), then a volley at the CELL that is up (START if the first is still up,
     *  else SHOOT_SECOND, from the side), then PARK. No time for the GARDEN and its volley: straight to PARK. */
    /** Extra rams into the GARDEN after the first pass (Tupu, 19-dec), and how far it backs off before each (y, in;
     *  GARDEN_PRE is at 14). */
    static final int GARDEN_BUMPS = 2;
    static final double GARDEN_BACKOFF_Y_IN = 17.0;
    /** Zig-zag on the bumps (Tupu, 19-dec): the 1st turned this much to the robot's right (clockwise), the 2nd as much to
     *  its left, so the intake sweeps POLLEN the straight pass left beside it. [supuesto: 12 deg] */
    static final double GARDEN_ZIG_DEG = 12.0;
    /** The corner ram's turn to the robot's right (Tupu, 19-dec: the POLLEN nearest the side wall still stays; ram
     *  the side wall). [supuesto: 20 deg] */
    static final double GARDEN_CORNER_DEG = 20.0;
    /** Strafe toward the side wall (robot's right, - in manual()) while the GARDEN passes creep in. Tupu's videos
     *  (19-dec): the straight pass went ~5 in (one POLLEN) off the side wall, where odometry put it at the wall, and the
     *  POLLEN in the corner stayed. [supuesto: 0.25] */
    static final double GARDEN_HUG_STRAFE = -0.25;
    /** Frame half-length / half-width (in, CAD: 429.8 x 425.0 mm) and the gap kept to the side wall on the zig bumps:
     *  turned, the frame reaches farther toward the wall, so the bump's x moves out just enough to keep this gap
     *  (Tupu, 19-dec: tight against the frame even if it looks very close). */
    static final double FRAME_HALF_L_IN = 8.46, FRAME_HALF_W_IN = 8.37, ZIG_WALL_GAP_IN = 0.5;

    protected void gardenRoute() {
        segment("shoot 1");
        shootAt(true, 2.0);
        double[] stop = {GARDEN_PRE[0], GARDEN_STOP_Y_IN + 1.5, 270.0};
        if (!inTime(GARDEN_PRE, CREEP_S + DWELL_S, stop)) { event = "no time for the GARDEN: PARK"; return; }
        segment("garden");
        gardenHug();
        gardenBumps(GARDEN_BUMPS, stop);
        // Tupu, 19-dec: the second volley always at the second CELL (no look, no fallback to the first), from the
        // corner SHOOT_SECOND as R1 (not FAR_WALL, where Fic Fondo starts and shoots). Only if it still fits with the
        // PARK.
        segment("shoot 2");
        farWallShot = false;
        double[] aim = SHOOT_SECOND;
        double go = travelS(red(follower.pose()), aim);
        // Tupu, 19-dec: the volley comes before the PARK: skipped only if no POLLEN could leave by LAST_RELEASE_S.
        if (carried <= 0 || t() + go > LAST_RELEASE_S) { event = "no time for the volley: PARK"; return; }
        travel(pose(aim), Math.max(2.5, 1.5 * go + 1.0));
        unjamBeforeVolley(aim);
        volley(aim, false, false, carried);
        carried = 0;
    }

    /** Tupu, 19-dec: the intake stays on out of the GARDEN (the 4th POLLEN is hard to get in), and that pressed the
     *  load into the shooter wheel: in 4 of 7 Garden runs (robot, 19-dec) it sat at 0 rpm at 8-9 A from the 2nd bump on,
     *  and volley()'s bounded spin-up fired anyway at 1071 / 1757 rpm. At SHOOT_SECOND: a short outtake pulse frees the
     *  wheel (only if not at speed on arrival), then up to GARDEN_SPINUP_MAX_S for the RPM (from 0, ~1.5-2 s on the robot), the PARK or not (the volley first). */
    static final double GARDEN_UNJAM_S = 0.3;         // [supuesto]
    static final double GARDEN_SPINUP_MAX_S = 2.5;    // [supuesto]

    protected void unjamBeforeVolley(double[] aim) {
        // Only when the wheel is not at speed on arrival (jammed): with it at speed the pulse only shuffled the load,
        // and in the twin a POLLEN then left slow and missed (2 of 10 runs, 3 of 4 in the CELL); volley() still does
        // its own short pulse before the gate.
        if (chassisOnly || robot.shooter.isAtTargetRPM()) return;
        segment("unjam");
        follower.hold(pose(aim));
        robot.intake.intakeOut();
        ElapsedTime p = new ElapsedTime();
        while (opModeIsActive() && p.seconds() < GARDEN_UNJAM_S) loop("unjam");
        robot.intake.stop();
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && w.seconds() < GARDEN_SPINUP_MAX_S && !robot.shooter.isAtTargetRPM()
                && t() < LAST_RELEASE_S - VOLLEY_S) loop("spin up");
        segment("shoot 2");
    }

    /** Fic Garden Park (Tupu, 19-dec): no volley at all; the GARDEN (straight pass, then bumps while the PARK fits), then
     *  PARK (BOTTOM by default). The robot must start EMPTY: it holds 4 (G407), so with the pre-loads in nothing fits. */
    static final int GARDEN_PARK_BUMPS = 4;

    protected void gardenParkRoute() {
        carried = 0;
        double[] stop = {GARDEN_PRE[0], GARDEN_STOP_Y_IN + 1.5, 270.0};
        if (!inTime(GARDEN_PRE, CREEP_S + DWELL_S, stop)) { event = "no time for the GARDEN: PARK"; return; }
        segment("garden");
        gardenHug();
        carried = 0;   // nothing is shot: garden() counts a load
        gardenBumps(GARDEN_PARK_BUMPS, stop);
        // Out of the GARDEN with the intake on (no POLLEN rolls out), then off: no 5th POLLEN on the way to PARK.
        drive(pose(new double[]{GARDEN_PRE[0] + 2.0, GARDEN_BACKOFF_Y_IN, GARDEN_PRE[2]}), 1.0);
        if (!chassisOnly) robot.intake.stop();
    }

    /** Bumps into the GARDEN after the straight pass, alternating: even ones the CORNER ram (turned GARDEN_CORNER_DEG to
     *  the robot's right, front toward the side wall, frame touching it: the creep drives into the corner for the
     *  POLLEN nearest the side wall, the one it kept missing), odd ones turned GARDEN_ZIG_DEG to its left, 0.5 in off
     *  the side wall. Each in until it stalls on the walls; each only while the rest of the route still fits. */
    protected void gardenBumps(int n, double[] stop) {
        for (int k = 0; k < n; k++) {
            boolean corner = k % 2 == 0;
            double zig = corner ? -GARDEN_CORNER_DEG : GARDEN_ZIG_DEG;
            double z = Math.toRadians(Math.abs(zig));
            double reach = FRAME_HALF_W_IN * Math.cos(z) + FRAME_HALF_L_IN * Math.sin(z);   // centre to the frame, along x
            double[] back = {Math.max(GARDEN_PRE[0], reach + (corner ? 0.0 : ZIG_WALL_GAP_IN)), GARDEN_BACKOFF_Y_IN,
                    GARDEN_PRE[2] + zig};
            if (!inTime(back, CREEP_S + DWELL_S, stop)) break;
            segment("garden bump " + (k + 1) + (corner ? " corner" : ""));
            if (!chassisOnly) robot.intake.intakeIn();
            drive(pose(back), 1.0);
            creep(false, GARDEN_STOP_Y_IN, -1, CREEP_S, GARDEN_HUG_STRAFE);   // in, pushed into the side wall
        }
        // Tupu's video (19-dec): backing out of the last bump, a POLLEN rolled out of the stopped intake. Keep it in.
        if (!chassisOnly && n > 0) robot.intake.intakeIn();
    }

    /** garden() pushed into the side wall: the straight pass, from GARDEN_PRE, in until it stalls, riding the wall. */
    protected void gardenHug() {
        carried = BALLS_PER_VOLLEY;
        approachWall(GARDEN_PRE, 2.0);
        creep(false, GARDEN_STOP_Y_IN, -1, CREEP_S, GARDEN_HUG_STRAFE);
    }

    /** A volley from the wall at the CELL believed up (START for the first, FAR_WALL for the second); false (go PARK)
     *  when the far-wall volley no longer leaves time to PARK. */
    protected boolean wallVolley(double travelTimeoutS) {
        farWallShot = true;
        if (!firstUp && !fitsFarWall()) { event = "no time for the far wall: PARK"; return false; }
        if (!firstUp) {
            // Up the lane only to FAR_WALL_LANE_EXIT, then diagonally to below the far FLOWER, then straight up. Up the lane
            // to the ENTRY's y (116) its side reached x 19.6 at y 108-124 and the turn out swept a corner further: it
            // pushed a partner parked at the TOP end of the LOADING ZONE (Fic Fondo, to x 19.0) into the wall (twin, 19-dec).
            if (red(follower.pose())[1] < FAR_WALL_LANE_EXIT[1] - 6.0) travel(pose(FAR_WALL_LANE_EXIT), 6.0);
            drive(pose(FAR_WALL_ENTRY), 3.0);
        }
        shoot(travelTimeoutS);
        return true;
    }

    /** The far-wall volley still opens before LAST_RELEASE_S and leaves time to PARK after it (QUALIS). */
    private boolean fitsFarWall() {
        double[] here = red(follower.pose());
        double work = travelS(here, FAR_WALL) + LOOK_S + VOLLEY_S;
        return t() + work <= LAST_RELEASE_S && fits(work + FAR_WALL_MARGIN_S, FAR_WALL);
    }
}
