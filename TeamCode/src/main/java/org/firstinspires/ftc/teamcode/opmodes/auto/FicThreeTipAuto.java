package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.util.RunLog;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.commands.fic.BurstPacer;
import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.commands.fic.FlowerScoopManeuver;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.robot.FicHeadingHandoff;

/**
 * Common base of the Fic Bot 3-TIP AUTOs (one subclass per route, R1, R2, R3, each with a Red and a Blue entry).
 *
 * Budget: the pre-load TIPs the first CELL (it starts with 3 NECTAR). After that each CELL is empty and needs 8 POLLEN,
 * so TIPs 2 and 3 take every POLLEN on our half: the partner's 4 pre-loads, the 2 FLOWERs and the GARDEN. The Fic holds
 * 4 and has no ball sensors, so pickups are timed. A TIP that finishes before TELEOP counts as AUTO (manual TU09
 * 10.5.B), so the last volley only has to leave before 30 s; PARK (5) is scored at the end of the AUTO.
 *
 * Init (gamepad1), chosen by the drive team before the match:
 *  - where our partner starts: dpad up = beside the far end (TOP) of our LOADING ZONE, dpad down = beside the near end
 *    (BOTTOM), dpad left = no-show (its 4 pre-loads lie in the LOADING ZONE, G304 note). Default no-show: that route
 *    stays in the middle of the LOADING ZONE, clear of a partner at either end.
 *  - mode: X = QUALIS (PARK always: a volley that would leave no time to park is skipped), Y = PLAYOFFS (every volley
 *    that can still TIP; PARK only with time left). Default QUALIS.
 *  - a TOP partner's pre-loads: A = ROW along its face toward the zone (default), LB = a column on its inner face taken
 *    nose in, RB = the same column taken in a pass alongside it (see COLUMN_*).
 *
 * Fallback ("shoot at the CELL that is up"): the AUTO keeps a belief of which CELL is up from what it fired (a volley
 * that dips the flywheel fired its balls; a CELL tips with TIP_NEED POLLEN) and checks it with the Limelight before
 * every volley, from the aim pose: >= UP_TAGS of that CELL's tags in view = up; none of them for LOOK_DOWN_S, with the
 * camera connected and >= UP_TAGS of any other HIVE tag (30-45) seen, = down (twin, 12-dic: from both shot poses, both
 * alliances and both tag layouts; robot, 17-dec: see UP_TAGS). No tag of either CELL = the camera is blind: it fires at
 * the CELL it came for (Joaquin, 18-dec). If the CELL it came for is down, it shoots the other one. Before a pickup, a TIP that the balls still to come cannot reach is not worth it: the route parks.
 *
 * A partner beside the LOADING ZONE leaves its 4 pre-loads on the TILES along its face toward the zone, each touching
 * it (G304.G). The drive team asks it to lay them starting ~3.5 in from the side wall [supuesto]: the Fic's centre cannot
 * get closer than ~9 in to the wall and its intake catches +-7.3 in around the centre.
 *
 * Poses are Pedro inches for RED (origin at the red audience-side corner); BLUE is the point reflection through the
 * field centre. Heading = direction of the front (intake); the shooter is at the rear. The follower starts at START
 * plus the selected field's correction (FicStartCorrection; back in init cycles the field).
 *
 * Chassis-only and step mode (the Tramos OpModes, FicR1Tramos): the same route and paths with the shooter, gate,
 * intake and camera off, the time checks off, and a pause at the end of each segment (see segment()).
 */
public abstract class FicThreeTipAuto extends LinearOpMode {
    /** Per-loop CSV of the real AUTO (not in step mode: the Tramos OpModes keep their own log). */
    private RunLog autoLog;
    public enum Partner { TOP, BOTTOM, NONE }
    /** How a TOP partner lays its 4 pre-loads: ROW along its face toward the LOADING ZONE (default), or a column on its
     *  inner face taken nose in (COLUMN_FRONT) or in a pass alongside it (COLUMN_PASS). BOTTOM and no-show: ROW. */
    public enum Layout { ROW, COLUMN_FRONT, COLUMN_PASS }
    public enum Mode { QUALIS, PLAYOFFS }

    public static final double FIELD_CENTER_IN = 70.587;
    public static final double AUTO_S = 30.0;

    // RED poses: x, y (inches), heading (deg).
    /** Squared against the audience wall, as FicPreloadAuto. */
    static final double[] START = {24.84, 8.46, 270.0};
    /** First-CELL shot pose, 1.05 m from the CELL on the bearing of the old 0.95 m spot (19.1, 32.7, 210). Twin with the
     *  shot measured on the robot (17-dec: hood 70.2, topspin, exit speed from video), the flywheel settled, 3 independent
     *  runs per rpm (red and blue mirror exactly): all 4 in at 2120-2240 rpm here, 2140-2220 at 0.95 m. */
    static final double[] SHOOT_FIRST = {15.69, 30.73, 210.0};
    /** Second-CELL shot pose: 2.5 in up the field from the 1.10 m spot (27.22, 116.68) at bearing 135 deg (between the
     *  LOADING ZONE and the far FLOWER, clear of a partner beside the far end). TIP 2 needs all 8 POLLEN in and the one
     *  lost is mostly the last into a nearly full CELL. Twin with the measured shot (17-dec), the whole R1 AUTO, 50
     *  QUALIS runs: at least 2 TIPs in 45 (exit-speed efficiency 0.506) and 28 (0.499, the low edge of the video) at
     *  the 1.10 m spot, 40 and 41 here, 39 and 42 at 3.5 in [twin; the launch spread is supuesto]. Picked by the worse
     *  efficiency. At the old 1.0 m spot (30.0, 113.9) never 4 of 4 in every run. */
    static final double[] SHOOT_SECOND = {27.22, 119.18, 135.0};

    /** No-show partner: its 4 pre-loads lie against the side wall at the LOADING ZONE's middle (y 105.9 in). Nose in;
     *  the intake catches +-7.3 in around the centre. */
    static final double LZ_MID_Y = 105.9, LZ_PRE_X = 16.0;
    static final double LZ_STOP_X_IN = 7.0;      // past the wall (centre 8.45 in at contact): the stall ends the creep
    static final double LZ_EXIT_X_IN = 20.0;     // back straight out before turning
    static final double LZ_LANE_OFFSET_IN = 4.0;
    /** Partner beside the LOADING ZONE: its pre-loads lie along its face (far end y ~115.9 in, near end y ~95.7 in). The
     *  Fic comes in nose first toward the partner at this x and creeps until it stalls on the balls and the partner. */
    static final double PARTNER_PICK_X = 9.5;
    static final double PARTNER_FAR_PRE_Y = 98.0, PARTNER_FAR_STOP_Y = 110.0;
    static final double PARTNER_NEAR_PRE_Y = 114.0, PARTNER_NEAR_STOP_Y = 101.5;
    /** After the partner pick-up: back this far away from the partner before turning (a turn in place sweeps +-11.9 in). */
    static final double PARTNER_BACKOFF_IN = 5.0;
    /** Partner beside the far end (TOP) with its pre-loads in a column on its inner face (toward the field centre): the
     *  partner spans x 0..15.0 in and y 117.4..132.4 in, the column lies at x 16.5 in, y 120.4..129.3 in [twin layout;
     *  where a real partner puts them is the drive team's call].
     *  FRONT: nose in toward the side wall on the column's centre line, creep until it stalls on the partner.
     *  PASS: alongside the partner's inner face, bottom to top, until it stalls on the far wall (y 141.2 in). The intake
     *  catches +-7.3 in around the centre and the body is 8.4 in to each side, so the centre at PASS_X leaves the balls
     *  ~0.1 in inside the catch with ~0.2 in to the partner [twin; the intake width is not measured]. */
    static final double COLUMN_TOP_Y = 124.9;
    static final double COLUMN_FRONT_PRE_X = 31.0, COLUMN_FRONT_STOP_X = 22.5;
    /** FRONT: up the lane only to LANE_Y, below the column (its bottom ball at y 120.4 in); out to OUT_X still below it;
     *  straight up at OUT_X to the column's centre line, ~9.7 in from the balls; then nose first to the PRE pose. Up the
     *  lane at x 28 in, the side ran ~1.1-1.7 in from the balls, and blue's 1-4 in of drift between where the robot is
     *  and where it believes it is swept the column into the corner (twin, 14-dic: blue, 3 of 50 seeds, no pre-load
     *  picked, no TIP 2; going out to 31 in still swept 1 of them). */
    static final double COLUMN_FRONT_LANE_Y = 104.0, COLUMN_FRONT_OUT_Y = 110.0, COLUMN_FRONT_OUT_X = 36.0;
    static final double COLUMN_PASS_X = 23.6, COLUMN_PASS_PRE_Y = 108.0, COLUMN_PASS_STOP_Y = 134.0;

    /** GARDEN: 4 POLLEN against the audience wall, y 1.4 in, x 1.4..10.0 in. Nose in. */
    static final double[] GARDEN_PRE = {8.5, 14.0, 270.0};
    static final double GARDEN_STOP_Y_IN = 7.0;  // past the wall: the stall ends the creep
    /** FLOWER presses: targets past the contact so the body keeps pushing the base [twin: contact at y 127.7 / x 13.4 in
     *  with the Fic body; measure on the field]. */
    static final double[] FLOWER_FAR = {47.19, 128.2, 90.0};
    static final double[] FLOWER_SIDE = {12.8, 47.19, 180.0};
    /** Pre point before a FLOWER pose, where Pedro stops and pull() takes over at CONTACT_POWER. Pedro gets there on a
     *  last leg of FLOWER_LINE_UP_IN along the FLOWER's axis, already at its heading: without it, it arrived sliding
     *  sideways (up to 0.86 m/s) and still turning next to the ring. A 4 in pre point without the pala still slid in
     *  sideways at up to 0.79 m/s in some runs, so it stays at 8 in, which the pala's bar needs anyway (twin, 18-dic). */
    static final double PRE_FLOWER_IN = 8.0, FLOWER_LINE_UP_IN = 6.0;
    /** The front meets the FLOWER's base this far before the FLOWER pose (twin, 18-dic: 0.277 m centre to centre). */
    static final double FLOWER_FRONT_SHORT_IN = 0.5;
    /** PARK: in the middle of the LOADING ZONE's depth (x < 11.48 in), at the end away from the partner (it may park in
     *  the zone's end next to it). The robot (~17 in wide) is in the zone with its center from ~9 in (touching the
     *  wall: no LEAVE) to ~20 in, and by now a hand-placed start off by a degree or two has drifted the odometry up to
     *  ~5 in either way (twin): x 16 missed the zone (1 seed in 50) and x 12 touched the wall (3 in 50). */
    static final double PARK_X = 14.0;
    static final double PARK_Y_PARTNER_TOP = 100.0, PARK_Y_PARTNER_BOTTOM = 111.0, PARK_Y_NONE = 105.9;
    /** Lane for long legs between the bottom and the top of our half: clear of the side FLOWER, the HIVE frame (x 45.9)
     *  and a partner beside the near end of the LOADING ZONE (box to x ~15) while the robot turns (+-11.9 in at
     *  45 deg). */
    static final double LANE_X_IN = 28.0;
    /** The turn into the lane spreads over LANE_IN_PER_90_IN per 90 deg of turn (15-40 in): over 15 in, a 90-120 deg
     *  turn at speed asked for 2300-3000 deg/s^2 of yaw and 11 m/s^2 at the corner, above what the wheels give
     *  (mu g / wheel radius ~2285 deg/s^2, mu g 9.81 m/s^2; sim, free motion). Yaw acceleration goes as turn / length:
     *  24 in for 90 deg still gave 2350. */
    static final double LANE_IN_PER_90_IN = 28.0;

    /** Flywheel speed for the volleys at the second CELL (SHOOT_SECOND), the flywheel settled. Twin with the
     *  measured shot (17-dec), the whole R1 AUTO from the 1.10 m spot, 50 QUALIS runs per value (RPM_FIRST 2140): at least 2 TIPs in 30 at
     *  2160, 45 at 2180, 38 at 2200. TIP 2 needs all 8 POLLEN in, and the one lost is mostly the last into a nearly full
     *  CELL [twin; the launch spread is supuesto, recalibrate on the robot]. 18-dec: with paced volleys, the flywheel
     *  fitted to the robot's 17-dec logs and the indexer feeding, R1 Solo, 50 runs per group (2 eta x 2 alliances, worst
     *  group): 35/50 at 2180 (RPM_FIRST 2140), 42 at 2200 (RPM_FIRST 2160), 36 at 2220 (RPM_FIRST 2180) [twin]. */
    static final double RPM = 2200.0;
    /** Flywheel speed for the volleys at the first CELL (SHOOT_FIRST, 1.05 m). Lower than RPM: the first volley leaves
     *  at ~3.2 s, still on the spin-up overshoot (twin: exit speed ~2 % above the settled wheel at the same target;
     *  the robot read 2143 rpm for 2090 from 1.8 to ~4.3 s, 16-dec log). Twin with the measured shot (17-dec), the whole
     *  R1 AUTO, 50 QUALIS runs per value (RPM 2180): at least 2 TIPs in 31 at 2100, 44 at 2120, 45 at 2140 and 2160,
     *  37 at 2180, 25-29 at 2220 [twin; the launch spread is supuesto, recalibrate on the robot]. 18-dec, paced: 2160
     *  with RPM 2200 (see RPM). */
    static final double RPM_FIRST = 2160.0;
    /** Flywheel speed for the later volleys at the first CELL (3a and 3b after TIP 2, a fallback to it), the flywheel
     *  settled. At RPM_FIRST, settled, the 3a volley left ~1.7 % slower than the first one and lost 4.8 % of its balls
     *  (twin, 17-dec, 100 PLAYOFFS runs). Whole R1 AUTO, 500 PLAYOFFS runs per value (eta 0.506): 2 TIPs and 4 POLLEN
     *  in the third CELL in 312 at 2140, 335 at 2180, 358 at 2200, 359 at 2220. Candidate: not yet checked at eta
     *  0.499, in QUALIS or against the forced failures. */
    static final double RPM_FIRST_SETTLED = 2200.0;
    /** FEED_S: the 4th ball leaves GATE_PASS_S + 3 BALL_EVERY_S = 1.09 s after the open command (twin, 17-dic); 1.3 s
     *  leaves ~0.2 s of margin, as FicAutoShoot.FEED_S on the robot. */
    static final double SPINUP_S = 1.5, SETTLE_S = 0.15, FEED_S = 1.3;
    static final double CREEP_POWER = 0.30, CREEP_S = 1.8, HEADING_KP = 1.5;
    /** At the wall: stopped when it moves under STALL_IN in STALL_S (odometry can be 2-3 in off after the lane, so the
     *  stop is not a pose). The dwell covers one retry of a ball the intake missed (it comes back ~0.5 s later). */
    static final double STALL_IN = 0.15, STALL_S = 0.15, DWELL_S = 0.6;
    /** Before a creep: hold until the robot moves slower than this (in/s), at most SETTLE_MAX_S. */
    static final double SETTLE_IN_PER_S = 10.0, SETTLE_MAX_S = 0.35;
    static final double WALL_GAP_IN = 5.0;
    /** On the FLOWER's base, counted from the contact: 4 POLLEN at ~0.5 s each. The Pedro press reached the base 0.3 s
     *  into its 3.2 s, so it had 2.9 s on it (twin, 18-dic); 2.6 s in all gave 3 (twin). */
    static final double FLOWER_PRESS_S = 2.9;
    /** From the pre point to the contact at FicBotConstants.FlowerPickup.CONTACT_POWER, squaring included: 0.85-1.0 s
     *  (twin, 18-dic, red seed 0). Also the cap before pressing anyway. */
    static final double FLOWER_REACH_S = 1.0;
    /** A stop this far before the expected contact still counts as the contact (odometry error, A2 H3: 2-3 in). */
    static final double CONTACT_TOLERANCE_IN = 3.0;
    static final double FLOWER_PULL_S = FLOWER_REACH_S + FLOWER_PRESS_S;
    /** The press aims this far past the FLOWER pose, so the body always ends on the FLOWER and the intake reaches the
     *  bottom POLLEN (~2.6 cm of reach to spare, twin): with the odometry error of A2 (H3) the robot believed it was at
     *  the pose 2.1 in short of the base and pulled none (twin, 14-dic: blue, 8 of 100 runs). Clean, the body already
     *  stops ~2 in before the pose on the FLOWER, so this only adds push. */
    static final double FLOWER_PRESS_PAST_IN = 3.0;
    /** No volley opens after this: nothing would leave before the robot is disabled. Balls that land after the TIP count
     *  is out of reach still stay in the CELL for TELEOP. */
    static final double LAST_RELEASE_S = 29.6;
    /** Chassis only: PARK's leg timeout (no AUTO clock to cut it). */
    static final double CHASSIS_PARK_S = 8.0;
    /** From the first CELL's shot pose: the GARDEN pickup and back to the gate opening of its volley. Twin, 14-dic, R1,
     *  38 runs: 4.1-5.1 s from the last ball of the volley before to the first ball of the GARDEN's (median 4.56), and
     *  the first ball leaves after the gate opens, so 5.0 s covers them all. The straight-line estimate said ~6.1 s. */
    static final double GARDEN_CYCLE_S = 5.0;
    /** Time to drive a leg: PARK_BASE_S + path length (pathIn, by the lane for long legs) / PARK_IN_PER_S [twin: an 89 in
     *  lane leg to PARK with its last corner took ~3.6 s; 45 in/s on the straight distance parked at 30.2 s]. */
    static final double PARK_BASE_S = 0.8, PARK_IN_PER_S = 35.0, PARK_MARGIN_S = 0.3;
    /** Aim hold + feed of one volley, for the QUALIS time check (twin: ~1.3 s on a settled pose). */
    static final double VOLLEY_S = SETTLE_S + FEED_S + 0.3;
    static final double AIM_IN = 1.0, AIM_DEG = 1.5;   // on the aim pose before a volley
    /** Aim by tags (14-dic, odometry robustness): at SHOOT_FIRST / SHOOT_SECOND the volley also turns until the tx of
     *  the CELL tags in view matches FicAutoShoot's calibration at that pose (mean error within TAG_TOL_DEG), so a
     *  pose the odometry has drifted from still points at the CELL. Off by default (relocalization only behind
     *  a flag); B in init turns it on. Twin, A2 odometry error H3: the balls that miss the CELL go from 12 to 41 in 50
     *  PLAYOFFS runs, all from volley 2 on. */
    public static boolean AIM_BY_TAGS = false;
    /** Tag aim: tolerance, largest turn off the planned heading, time on the aim before a frame counts (the image lags
     *  the turn), and the sign of the turn for a positive tx error [twin: -1 converges; with +1 a 3.7 deg error grew to
     *  9.3; the camera looks out of the back]. After TAG_MAX_TURNS corrections it fires on the odometry's aim.
     *  Tolerance 2 deg: with 1 deg it also turned on exact odometry (twin, 100 runs: 2.9 corrections per run, tag error
     *  median 0.5 and p90 0.9 deg, the tags' own noise), TIP 2 came 0.7 s later and GARDENs were skipped. */
    static final double TAG_TOL_DEG = 2.0, TAG_MAX_DEG = 8.0, TAG_SETTLE_S = 0.12, TAG_SIGN = -1.0;
    static final int TAG_MAX_TURNS = 3;
    /** Short TIP seen early (14-dic): at the end of the side FLOWER pull a raised first CELL shows its tags above the image
     *  centre (twin, 400 R1 runs, both alliances: ty +5.7..+7.2 deg over the last 2 s of the pull when it is up; no tag,
     *  or below 0, when it is down). None above SHORT_TY_DEG over the last SHORT_WINDOW_S of the pull, with the camera
     *  connected, = the TIP we counted into the second CELL did not happen: the load goes there at once, without the look
     *  and the detour from the first CELL's aim pose, and in PLAYOFFS the GARDEN then goes to the CELL that rises. Earlier
     *  in the pull the lowered CELL shows tags up to +8.3 deg on the way in, so only the end of the pull counts. Off by
     *  default; dpad right in init turns it on [twin; the real ty and the mount's pitch are not measured]. */
    public static boolean SHORT_TIP_CHECK = false;
    static final double SHORT_TY_DEG = 0.0, SHORT_WINDOW_S = 2.0;

    /** Tags under each CELL (manual 9.9: tag36h11, IDs 30-45), seen in the twin from our shot poses [supuesto: which ID
     *  is under which CELL on the real field follows the simulator's field model; check on the field]. */
    static final int[] RED_FIRST_TAGS = {34, 35, 36, 37}, RED_SECOND_TAGS = {30, 31, 32, 33};
    static final int[] BLUE_FIRST_TAGS = {42, 43, 44, 45}, BLUE_SECOND_TAGS = {38, 39, 40, 41};
    /** A TIP takes ~2.3 s after the last ball (twin): no "down" is trusted sooner after a volley. */
    static final double TIP_SETTLE_S = 2.5;
    /** A watched CELL counts as still up when it showed its tags this recently (a TIP ~2.1 s after the last ball hides
     *  them; twin: TIP 2 ~18.5 s, far FLOWER pull ends ~19.7-20.1 s). */
    static final double WATCH_RECENT_S = 0.6;
    /** Robot, 17-dec (camera log of the R1 legs, 18:44): from the aim poses the real camera sees
     *  at most 3 of the raised CELL's tags at SHOOT_FIRST and almost always 1 at SHOOT_SECOND (2 in 1 frame of 1403);
     *  a CELL that tips moves its tags up and out of the image (both poses), so a lowered CELL shows none. With 2, the
     *  raised second CELL never counted as seen up on the robot (the twin decodes all 4). */
    static final int UP_TAGS = 1;
    /** On the aim pose this long before firing at a CELL that shows some but not UP_TAGS of its tags (an up CELL ends the
     *  look at its first frame with UP_TAGS). Also the look's share of a volley's time budget (worth / fits). */
    static final double LOOK_S = 0.3;
    /** On the aim pose this long with the camera connected and none of the CELL's tags in view = down. With the CELL down
     *  the camera may see no tag at all, so "no result" counts as none (a disconnected camera never triggers it). Longer
     *  than a blind burst plus the camera's latency: with 0.3 s, a 0.5 s blind burst 0.1 s late read "down" on a raised
     *  CELL (twin, 14-dic, 25 seeds: QUALIS >= 2 TIPs 92 % on red, 2 runs sent POLLEN into the lowered CELL). Only a CELL
     *  that really is down pays it. */
    static final double LOOK_DOWN_S = 0.8;
    /** Looks again (LOOK_DOWN_S each) when a CELL reads down that no TIP of ours can have lowered (see shoot()) [twin,
     *  14-dic: a 2.5 s blackout over R1's 2b look cost a ~7 s detour to the other CELL and back, and with it TIP 3]. */
    static final int RECHECK_LOOKS = 2;
    /** POLLEN that tip a CELL: the first one starts with 3 NECTAR and tips with 3; an empty one with 8 (twin, 12-dic:
     *  3 NECTAR + 2 POLLEN and 7 POLLEN do not tip). */
    static final int FIRST_START_NEED = 3, TIP_NEED = 8, BALLS_PER_VOLLEY = 4;
    /** Partial volley: the gate lets balls through from GATE_PASS_S after the open command, one every BALL_EVERY_S, and
     *  stops them GATE_PASS_S after the close command. Gate: goBILDA 25-3 Speed, 0.11 s/60 deg (catalog) over the
     *  measured 0.15 -> 0.0 stroke (~40.5 deg, inferred 270 deg span) = 0.074 s, passing at half. One ball every
     *  0.32-0.37 s with the intake at 0.8 (robot video, 17-dec); 1.0 is not measured. Calibrate on the robot, 4.4. */
    static final double GATE_PASS_S = 0.04, BALL_EVERY_S = 0.35;
    /** The flywheel dips this much below its target while balls leave (twin: ~50-80 rpm a ball); no dip = nothing fired. */
    static final double FIRE_DIP_RPM = 40.0;
    /** One ball leaving: a drop of at least BALL_DIP_RPM below the running peak; the next is counted from BALL_REARM_S
     *  later [twin; calibrate on the robot, 4.4]. */
    static final double BALL_DIP_RPM = 25.0, BALL_REARM_S = 0.15;

    protected abstract boolean isBlue();
    /** Short name shown in init and telemetry (R1, R2, R3). */
    protected abstract String routeName();
    /** The route after START: pickups and volleys, returning before PARK. Ends early (returns) when a step does not fit. */
    protected abstract void route();

    protected FicBotContainer robot;
    protected Follower follower;
    private final ElapsedTime clock = new ElapsedTime();
    protected String step = "init";
    protected Partner partner = Partner.NONE;
    protected Mode mode = Mode.QUALIS;
    protected boolean aimByTags = AIM_BY_TAGS;
    protected boolean shortTipCheck = SHORT_TIP_CHECK;
    /** Rise watch (SHORT_TIP_CHECK): the CELL watched (0 = first), from when frames count, the last frame it showed risen. */
    private int riseCell = -1;
    private double riseFromT = 1e9, riseUpT = -10.0;
    /** Aim by tags, for the logs: each frame used, "t:error>held heading" (RED degrees). */
    private final StringBuilder tagLog = new StringBuilder();
    protected Layout layout = Layout.ROW;
    protected int volleys = 0;
    /** Chassis only (Tramos): no shooter, gate, intake or camera; a volley holds its aim pose and counts its balls as
     *  fired (holdAim), so the belief, and with it every path, follows a clean QUALIS run. No time check skips a step
     *  or cuts a leg (fits(), inTime(), LAST_RELEASE_S, park()). */
    protected boolean chassisOnly = false;
    /** Current draw of the hubs and motors, logged every loop (Tupu, 19-dec: the fuse blew). */
    private org.firstinspires.ftc.teamcode.util.FicCurrentMonitor amps;
    /** Step mode (Tramos): R1's route calls segment() at each step; the subclass pauses there. */
    protected boolean stepMode = false;
    /** Step mode, starting from a later segment: the segments before it do not move (drive, chain, creep, pull and the
     *  aim hold return at once) and only update the belief. */
    protected boolean skipping = false;
    /** Seconds spent in step-mode pauses, left out of t(). */
    protected double pausedS = 0.0;
    protected boolean lastBack = false;
    /** Belief: which CELL is up (true = the first, the one SHOOT_FIRST faces) and the POLLEN in each since it rose. */
    protected boolean firstUp = true;
    protected int[] inCell = {0, 0};
    protected int[] need = {FIRST_START_NEED, TIP_NEED};
    /** The last TIP we counted but the camera has not seen: that CELL, and its count and need before the TIP. */
    private int suspect = -1, suspectIn = 0, suspectNeed = 0;
    private int watchCell = -1;
    private double watchUpT = -10.0;
    protected int fallbacks = 0;
    /** Balls believed in the robot: 4 after a pickup (no ball sensors), less what the volleys fired. */
    protected int carried = BALLS_PER_VOLLEY;
    /** The camera has seen which CELL is up since the belief last changed by counting. */
    protected boolean confirmed = true;
    protected String event = "-";
    private double lastVolleyEnd = -10.0;
    private int lookFrames = 0, lookBest = 0;

    protected Pose pose(double[] p) {
        PoseFactory f = PoseFactory.degrees();
        if (!isBlue()) return f.of(p[0], p[1], p[2]);
        return f.of(2 * FIELD_CENTER_IN - p[0], 2 * FIELD_CENTER_IN - p[1], (p[2] + 180.0) % 360.0);
    }

    /** This alliance's pose, back in RED coordinates. */
    protected double[] red(Pose q) {
        double h = Math.toDegrees(q.heading());
        if (!isBlue()) return new double[]{q.x(), q.y(), h};
        return new double[]{2 * FIELD_CENTER_IN - q.x(), 2 * FIELD_CENTER_IN - q.y(), h - 180.0};
    }

    protected double t() { return clock.seconds() - pausedS; }

    /** Reads the init selection from gamepad1 (see the class comment). */
    protected void readSelection() {
        if (gamepad1.dpad_up) partner = Partner.TOP;
        if (gamepad1.dpad_down) partner = Partner.BOTTOM;
        if (gamepad1.dpad_left) partner = Partner.NONE;
        if (gamepad1.x) mode = Mode.QUALIS;
        if (gamepad1.y) mode = Mode.PLAYOFFS;
        if (gamepad1.a) layout = Layout.ROW;
        if (gamepad1.left_bumper) layout = Layout.COLUMN_FRONT;
        if (gamepad1.right_bumper) layout = Layout.COLUMN_PASS;
        if (gamepad1.b) aimByTags = true;
        if (gamepad1.dpad_right) shortTipCheck = true;
        if (gamepad1.back && !lastBack) FicStartCorrection.next();
        lastBack = gamepad1.back;
    }

    /** Init telemetry (telemetry.update() is the caller's). */
    protected void initTelemetry() {
        telemetry.addData("init", "3 TIPs %s: dpad up/down/left = partner TOP/BOTTOM/NO-SHOW, X/Y = QUALIS/PLAYOFFS, "
                + "A/LB/RB = TOP pre-loads ROW/COLUMN nose in/COLUMN pass, dpad right = short-TIP check, back = field", routeName());
        telemetry.addData("partner", partner.name());
        telemetry.addData("layout", layout().name());
        telemetry.addData("mode", mode.name());
        startTelemetry();
    }

    /** The selected field's correction and the nominal START of this alliance (field inches and cm). */
    protected void startTelemetry() {
        telemetry.addData("field", FicStartCorrection.summary());
        Pose s = pose(START);
        telemetry.addData("START " + (isBlue() ? "BLUE" : "RED"), FicStartCorrection.describe(s.x(), s.y(), Math.toDegrees(s.heading())));
        telemetry.addLine(FicStartCorrection.placement(isBlue(), START, 2 * FIELD_CENTER_IN));
        telemetry.addLine(FicStartCorrection.FRAME);
    }

    /** RED pose the follower starts from: START corrected for the selected field. */
    protected double[] startPose() {
        return FicStartCorrection.correct(START);
    }

    /** RED pose where the robot is placed when the AUTO starts (step mode overrides it for a later segment). */
    protected double[] placedPose() {
        return startPose();
    }

    /** After the start, before the route (step mode writes its log header here). */
    protected void onStart() {}

    /** Marks the start of a route step; R1 calls it with its step names. Step mode overrides it to pause between them. */
    protected void segment(String name) {
        step = name;
    }

    /** After PARK (step mode logs the last segment). */
    protected void endSegments() {}

    /** More lines in the running telemetry (before update()). */
    protected void extraTelemetry() {}

    /** The partner's layout that applies: columns only with a TOP partner. */
    protected Layout layout() {
        return partner == Partner.TOP ? layout : Layout.ROW;
    }

    @Override
    public void runOpMode() {
        robot = new FicBotContainer(hardwareMap);
        amps = new org.firstinspires.ftc.teamcode.util.FicCurrentMonitor(hardwareMap, getClass().getSimpleName());
        follower = FicPedroConstants.create(hardwareMap);
        FicStartCorrection.reset();
        follower.setPose(pose(placedPose()));
        follower.update();
        try {
            while (!isStarted() && !isStopRequested()) {
                readSelection();
                initTelemetry();
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            // Always set the pose again at START: the field (or the start segment) may have changed in init, and the
            // odometry keeps whatever the robot was moved during init (robot, 18-dec, blue R1 Tramos: 6.5 min in init,
            // it believed it was at (70.7, 118.9, 328 deg) instead of (116.3, 132.7, 90 deg) and spun at the start).
            follower.setPose(pose(placedPose()));
            follower.update();
            if (!stepMode) {
                autoLog = RunLog.open(getClass().getSimpleName(), "step", "event", "volleys", "x_in", "y_in", "h_deg",
                        "target_rpm", "rpm", "cell", "look_best", "look_frames");
                autoLog.header("alliance", isBlue() ? "BLUE" : "RED");
            }
            clock.reset();
            onStart();
            // the flywheel stays at speed the whole AUTO (the first volley is at the first CELL)
            if (!chassisOnly) robot.shooter.setTargetRPM(RPM_FIRST);
            route();
            robot.shooter.stop();
            robot.intake.stop();
            if (stepMode) segment("park");
            park();
            endSegments();
            step = "done";
            follower.stop();
            while (opModeIsActive()) loop("done");
        } finally {
            if (autoLog != null) autoLog.close();
            if (amps != null) amps.close();
            robot.stopAll();
            follower.stop();
            follower.update();
        }
    }

    protected double[] parkPose() {
        double y = partner == Partner.TOP ? PARK_Y_PARTNER_TOP : partner == Partner.BOTTOM ? PARK_Y_PARTNER_BOTTOM : PARK_Y_NONE;
        return new double[]{PARK_X, y, 180.0};
    }

    /** Seconds to PARK from a RED pose, by the path park() takes. */
    protected double parkTravelS(double[] from) {
        double[] g = parkPose();
        if (!parkSideStep(from, g)) return travelS(from, g);
        double[] side = parkTurnFirst(from) ? new double[]{PARK_TURN_X_IN, g[1], g[2]} : new double[]{from[0], g[1], from[2]};
        return PARK_BASE_S + (pathIn(from, side) + pathIn(side, g)) / PARK_IN_PER_S;
    }

    /** A short leg to PARK first slides along the zone to the PARK's y, holding its heading, and only then turns into the
     *  zone: turning on the way swept a corner into a partner parked at the zone's other end (corner up to ~12 in from
     *  the center; twin: R1/R2/R3 red, partner parking at the far end, wedged against it for up to 10 s). */
    /** From far out in the field (FAR_WALL, x ~58) the side step went down at that x holding its heading, then turned
     *  90 deg on the 44 in leg into the zone: that turn swept a corner into a partner parked at the TOP end (Fic Fondo
     *  at y 118.5, twin 19-dec: pushed 9 in, out of the zone). From there it goes instead to PARK_TURN_X_IN at the
     *  PARK's y, turning on the way (far from the zone), and slides in square. */
    static final double PARK_TURN_X_IN = 28.0;

    private static boolean parkTurnFirst(double[] from) {
        return from[0] > PARK_TURN_X_IN + 6.0;
    }

    private static boolean parkSideStep(double[] from, double[] g) {
        return Math.abs(g[1] - from[1]) < 30.0 && Math.abs(g[1] - from[1]) > 2.0 && Math.abs(g[0] - from[0]) > 2.0;
    }

    /** QUALIS: true if `seconds` more of work ending at RED pose `end` still leaves time to PARK. PLAYOFFS: always true
     *  (the volleys themselves stop at LAST_RELEASE_S). */
    protected boolean fits(double seconds, double[] end) {
        if (mode == Mode.PLAYOFFS || chassisOnly) return true;
        return t() + seconds + parkTravelS(end) <= AUTO_S - PARK_MARGIN_S;
    }

    /** Both modes go to PARK when the route ends: QUALIS has kept the time for it (fits()); PLAYOFFS has not, and tries
     *  anyway, since a late try costs nothing (twin: the straight-line estimate it used to skip with left PARK at 23 %
     *  of the PLAYOFFS runs when 70 % made it). */
    protected void park() {
        if (!chassisOnly && AUTO_S - t() < 0.5) return;
        step = "park";
        double[] f = red(follower.pose()), g = parkPose();
        double timeout = chassisOnly ? CHASSIS_PARK_S : Math.max(1.0, AUTO_S - t() - 0.1);
        if (parkSideStep(f, g) && parkTurnFirst(f)) chain(timeout, new double[]{PARK_TURN_X_IN, g[1], g[2]}, g);
        else if (parkSideStep(f, g)) chain(timeout, new double[]{f[0], g[1], f[2]}, g);
        else travel(pose(g), timeout);
    }

    /** One control cycle: subsystems, follower, telemetry. */
    protected void loop(String what) {
        robot.periodic();
        if (amps != null) amps.update();
        follower.update();
        FicHeadingHandoff.save(follower.pose().x(), follower.pose().y(), follower.pose().heading(), isBlue());   // for the TeleOp's field-centric "forward"
        if (watchCell >= 0 && t() - lastVolleyEnd >= TIP_SETTLE_S && robot.limelight.isNewFrame()
                && robot.limelight.hasFreshResult()) {
            int n = 0;
            for (int id : tagsOf(watchCell == 0)) if (robot.limelight.seesTag(id)) n++;
            if (n >= UP_TAGS) watchUpT = t();
        }
        if (riseCell >= 0 && t() >= riseFromT && robot.limelight.isNewFrame() && robot.limelight.hasFreshResult())
            for (int id : tagsOf(riseCell == 0)) if (robot.limelight.tagTyDeg(id) > SHORT_TY_DEG) riseUpT = t();
        double[] r = red(follower.pose());
        if (autoLog != null) {
            autoLog.row(step, event, volleys, r[0], r[1], r[2], robot.shooter.getTargetRPM(),
                    robot.shooter.getCurrentRPM(), firstUp ? "FIRST" : "SECOND", lookBest, lookFrames);
            telemetry.addData("run", autoLog.fileName());
        }
        telemetry.addData("step", step);
        telemetry.addData("t", "%.2f", t());
        telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
        telemetry.addData("volleys", "%d", volleys);
        telemetry.addData("pose", "%.1f %.1f %.1f", r[0], r[1], r[2]);
        if (aimByTags) telemetry.addData("tag_aim", tagLog.toString().trim());
        telemetry.addData("partner", partner.name());
        telemetry.addData("layout", layout().name());
        telemetry.addData("mode", mode.name());
        telemetry.addData("cell", firstUp ? "FIRST" : "SECOND");
        telemetry.addData("event", event);
        telemetry.addData("look", "%d/%d", lookBest, lookFrames);
        extraTelemetry();
        telemetry.update();
    }

    protected void drive(Pose to, double timeoutS) {
        if (skipping) return;
        Pose from = follower.pose();
        follower.follow(Paths.line(from, to).linear(from, to));
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && w.seconds() < timeoutS) loop("drive");
    }

    /** Long legs between the bottom and the top of our half go up the lane: a straight line runs into the side FLOWER
     *  or the HIVE frame. */
    protected void travel(Pose to, double timeoutS) {
        double[] f = red(follower.pose()), g = red(to);
        if (Math.abs(g[1] - f[1]) < 30.0) { drive(to, timeoutS); return; }
        // Into the lane and turned within the first laneIn() inches, then straight along it square to the field (0/90/180/270
        // deg), turning to the final heading on the last leg: a robot turned 30 deg in the lane sweeps its corner to
        // x ~15.7 in and pushed a partner beside the near end of the LOADING ZONE (box to x ~17.5 in) for 5 s (twin).
        double laneH = Math.round(g[2] / 90.0) * 90.0;
        double[] in = {LANE_X_IN, f[1] + Math.copySign(laneIn(f, g), g[1] - f[1]), laneH};
        double[] up = {LANE_X_IN, g[1], Math.abs(g[0] - LANE_X_IN) < 1.0 ? g[2] : laneH};
        if (Math.abs(g[0] - LANE_X_IN) < 1.0) chain(timeoutS, in, up);   // a zero-length last leg stalls the follower
        else chain(timeoutS, in, up, g);
    }

    /** travel() to a FLOWER's pre point (RED), with the last FLOWER_LINE_UP_IN along the FLOWER's axis at its heading,
     *  so the robot ends square and moving straight at it, not sliding or turning next to the ring. */
    protected void travelLinedUp(double[] pre, double timeoutS) {
        double h = Math.toRadians(pre[2]);
        double[] f = red(follower.pose());
        double[] via = {pre[0] - FLOWER_LINE_UP_IN * Math.cos(h), pre[1] - FLOWER_LINE_UP_IN * Math.sin(h), pre[2]};
        if (Math.hypot(via[0] - f[0], via[1] - f[1]) < 1.0) { chain(timeoutS, pre); return; }   // no zero-length leg
        if (Math.abs(via[1] - f[1]) < 30.0) { chain(timeoutS, via, pre); return; }
        double laneH = Math.round(via[2] / 90.0) * 90.0;
        double[] in = {LANE_X_IN, f[1] + Math.copySign(laneIn(f, via), via[1] - f[1]), laneH};
        double[] up = {LANE_X_IN, via[1], Math.abs(via[0] - LANE_X_IN) < 1.0 ? via[2] : laneH};
        if (Math.abs(via[0] - LANE_X_IN) < 1.0) chain(timeoutS, in, up, pre);
        else chain(timeoutS, in, up, via, pre);
    }

    /** Follows RED waypoints as one path (no stop at the corners), turning linearly to each waypoint's heading along
     *  its leg. */
    protected void chain(double timeoutS, double[]... redPoints) {
        if (skipping) return;
        com.pedropathing.paths.Path[] legs = new com.pedropathing.paths.Path[redPoints.length];
        Pose a = follower.pose();
        for (int i = 0; i < redPoints.length; i++) {
            Pose b = pose(redPoints[i]);
            legs[i] = Paths.line(a, b).linear(a, b);
            a = b;
        }
        follower.follow(Paths.path(legs));
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && w.seconds() < timeoutS) loop("drive");
    }

    /** Aim pose for a CELL (true = first). Routes may shoot from other points. */
    protected double[] aimFor(boolean first) {
        return first ? SHOOT_FIRST : SHOOT_SECOND;
    }

    /** Mean (tx - calibrated tx) of our CELL tags in view, at SHOOT_SECOND (cellAPose) or SHOOT_FIRST; NaN if none is
     *  calibrated there. The calibration is FicAutoShoot's (AIM_TX_A_DEG at SHOOT_SECOND, AIM_TX_B_DEG at SHOOT_FIRST). */
    private double tagAimErrorDeg(boolean cellAPose) {
        double sum = 0;
        int n = 0;
        for (int[] tags : new int[][]{tagsOf(true), tagsOf(false)})
            for (int id : tags) {
                double e = robot.limelight.tagTxDeg(id) - FicAutoShoot.aimTxDeg(cellAPose, id);
                if (!Double.isNaN(e)) { sum += e; n++; }
            }
        return n == 0 ? Double.NaN : sum / n;
    }

    private static boolean contains(int[] a, int v) {
        for (int x : a) if (x == v) return true;
        return false;
    }

    private int[] tagsOf(boolean first) {
        if (isBlue()) return first ? BLUE_FIRST_TAGS : BLUE_SECOND_TAGS;
        return first ? RED_FIRST_TAGS : RED_SECOND_TAGS;
    }

    /** Seconds to drive between two RED poses (same estimate as PARK). */
    protected double travelS(double[] from, double[] to) {
        return PARK_BASE_S + pathIn(from, to) / PARK_IN_PER_S;
    }

    /** How far along a long leg the robot reaches the lane, turned square: in proportion to the turn (see
     *  LANE_IN_PER_90_IN), 15-40 in, and short of the end. */
    protected static double laneIn(double[] f, double[] g) {
        double laneH = Math.round(g[2] / 90.0) * 90.0;
        double turn = Math.abs(Math.IEEEremainder(laneH - f[2], 360.0));
        double d = Math.max(15.0, Math.min(40.0, LANE_IN_PER_90_IN * turn / 90.0));
        return Math.min(d, Math.abs(g[1] - f[1]) - 6.0);
    }

    /** Length of the path travel() drives between two RED poses: straight, or by the lane for long legs. */
    protected static double pathIn(double[] f, double[] g) {
        if (Math.abs(g[1] - f[1]) < 30.0) return Math.hypot(g[0] - f[0], g[1] - f[1]);
        double inY = f[1] + Math.copySign(laneIn(f, g), g[1] - f[1]);
        return Math.hypot(LANE_X_IN - f[0], inY - f[1]) + Math.abs(g[1] - inY) + Math.abs(g[0] - LANE_X_IN);
    }

    /** One volley at the CELL believed up: drive to its aim pose, look; if it is down, shoot the other one instead. When
     *  that CELL needs fewer balls than the robot carries, only those leave (partial volley) and the rest go to the CELL
     *  that rises after its TIP. Returns false when nothing was fired (too late, or no time to PARK in QUALIS). */
    protected boolean shoot(double travelTimeoutS) {
        return shoot(travelTimeoutS, true);
    }

    private boolean shoot(double travelTimeoutS, boolean mayUnload) {
        if (carried <= 0) return false;                         // nothing to shoot (a spare already took the load)
        boolean first = firstUp;
        double[] aim = aimFor(first);
        if (!approachShot(aim, travelTimeoutS)) return false;
        int r = volley(aim, first, true, carried);
        // Down, but no TIP of ours can have lowered it: the last one was seen to rise (no suspect) and this CELL is short
        // of a TIP. A blinded camera is likelier than a TIP we did not count (only a partner's could be), so it looks
        // again before the detour to the other CELL, which costs ~7 s.
        int c = first ? 0 : 1;
        for (int k = 0; r < 0 && k < RECHECK_LOOKS && suspect == -1 && inCell[c] < need[c]; k++) {
            if (k == 0) event = "recheck " + (first ? "FIRST" : "SECOND");
            r = volley(aim, first, true, carried);
        }
        if (r >= 0) return r > 0;
        // The CELL it came for is down: the other one is up (a TIP it did not count, or a partner's).
        fallbacks++;
        event = "fallback " + (first ? "FIRST" : "SECOND") + " down -> " + (first ? "SECOND" : "FIRST");
        return recover(first, aim, mayUnload);
    }

    /** A single full-volley attempt at the CELL specified by the route. */
    protected void shootAt(boolean first, double travelTimeoutS) {
        double[] aim = aimFor(first);
        if (carried > 0 && approachShot(aim, travelTimeoutS)) volley(aim, first, true, carried);
    }

    private boolean approachShot(double[] aim, double travelTimeoutS) {
        if ((!chassisOnly && t() > LAST_RELEASE_S) || !fits(travelS(red(follower.pose()), aim) + VOLLEY_S, aim)) return false;
        double[] here = red(follower.pose());
        if (Math.hypot(here[0] - aim[0], here[1] - aim[1]) > 2.0) {                                  // no zero-length leg
            double timeout = Math.max(travelTimeoutS, 1.5 * travelS(here, aim) + 1.0);
            // QUALIS: a leg that runs late (blocked) gives up when the volley and PARK would no longer fit.
            if (mode == Mode.QUALIS && !chassisOnly) timeout = Math.min(timeout, Math.max(0.5, AUTO_S - PARK_MARGIN_S - parkTravelS(aim) - VOLLEY_S - t()));
            travel(pose(aim), timeout);
            if (!fits(VOLLEY_S, aim)) return false;
        }
        return true;
    }

    /** The CELL `first` (believed up, aimed from `aim`) is down, so the other one is up: shoot it what it still lacks and
     *  unload the rest to the CELL its TIP raises. It looks at the other CELL first: if that one reads down too, the
     *  camera is what failed, so it goes back to the CELL it came for (see below). */
    private boolean recover(boolean first, double[] aim, boolean mayUnload) {
        int[] needWas = need.clone(), inWas = inCell.clone();
        boolean confirmedWas = confirmed;
        int suspectWas = suspect, suspectInWas = suspectIn, suspectNeedWas = suspectNeed;
        firstUp = !first;
        confirmed = true;
        int o = first ? 1 : 0;
        boolean recount = suspect == o;
        if (recount) { need[o] = suspectNeed; inCell[o] = need[o] - 1; }  // the TIP we counted did not happen: >= 1 short
        else { inCell[o] = 0; need[o] = TIP_NEED; }                       // a TIP we did not count (a partner's)
        suspect = -1;
        double[] other = aimFor(!first);
        if (t() > LAST_RELEASE_S || !fits(travelS(aim, other) + VOLLEY_S, other)) return false;
        double[] here = red(follower.pose());
        if (Math.hypot(here[0] - other[0], here[1] - other[1]) > 2.0)                               // no zero-length leg
            travel(pose(other), 1.5 * travelS(here, other) + 1.0);
        // The first CELL (3 NECTAR) that did not tip lacks 1-2 POLLEN: send 2, keep the rest for the CELL its TIP raises.
        // An empty CELL's shortfall is unknown: send everything.
        int n = recount && need[o] == FIRST_START_NEED ? 2 : carried;
        int fired = volley(other, !first, true, Math.min(n, carried));
        if (fired < 0) {
            // Both CELLs read down, and one is always up. From the aim poses a CELL that is down shows no tag at all
            // (twin), so "down" rests only on the absence of tags: a blinded camera (glare, a robot in the way, a dropped
            // stream) reads the same. Trust the count and fire where it came from, without looking (twin, 14-dic: a 3 s
            // blackout on the 3rd volley's look sent its 4 POLLEN into the lowered CELL in 4 of 4 runs).
            event = "blind: both down -> back to " + (first ? "FIRST" : "SECOND");
            need = needWas; inCell = inWas; confirmed = confirmedWas;
            suspect = suspectWas; suspectIn = suspectInWas; suspectNeed = suspectNeedWas;
            firstUp = first;
            if (t() > LAST_RELEASE_S || !fits(travelS(other, aim) + VOLLEY_S, aim)) return false;
            travel(pose(aim), 1.5 * travelS(red(follower.pose()), aim) + 1.0);
            return volley(aim, first, false, carried) > 0;
        }
        if (fired > 0 && carried > 0 && mayUnload) {
            if (recount && inCell[o] < need[o]) inCell[o] = need[o];       // what it still lacked went in: count its TIP
            if (inCell[o] >= need[o]) countTip(o);
            event = "unload " + carried + " -> " + (firstUp ? "FIRST" : "SECOND");
            shoot(3.0, false);
        }
        return fired > 0;
    }

    /** Flywheel target for a volley from `aim` at the first (true) or second CELL. */
    protected double volleyRpm(double[] aim, boolean first) {
        return first ? (volleys == 0 ? RPM_FIRST : RPM_FIRST_SETTLED) : RPM;
    }

    /** Holds the aim pose until the robot is on it and the flywheel is at speed (both bounded by SPINUP_S), opens the
     *  gate and feeds for FEED_S, closes it. With look, it also reads the CELL's tags while it settles: when they say
     *  the CELL is down (none for LOOK_S on the aim, at least TIP_SETTLE_S after the last volley) it does not
     *  fire and returns -1. Else returns the balls it believes it fired (0 if the flywheel did not dip). A path can end a
     *  few degrees off: at 1 m, 5 deg puts the ball ~9 cm aside, so the hold finishes the turn before the gate opens. */
    protected int volley(double[] aim, boolean first, boolean look, int balls) {
        if (chassisOnly) return holdAim(aim, first, balls);
        if (t() > LAST_RELEASE_S) return 0;
        robot.shooter.setTargetRPM(volleyRpm(aim, first));
        Pose target = pose(aim);
        follower.hold(target);
        ElapsedTime w = new ElapsedTime();
        double settled = -1;
        int frames = 0, best = 0, otherBest = 0;
        double onAimS = 0, lastT = t();
        int[] ids = tagsOf(first);
        lookFrames = 0; lookBest = 0;
        // Aim by tags (AIM_BY_TAGS): aimH is the heading held; it moves to where the tags say the CELL is.
        boolean tagAim = aimByTags && (aim == SHOOT_FIRST || aim == SHOOT_SECOND);
        boolean tagSeen = false, tagOk = false;
        int tagTurns = 0;
        double aimH = aim[2];
        while (opModeIsActive() && t() < LAST_RELEASE_S) {
            loop("aim");
            double[] r = red(follower.pose());
            double dh = Math.abs(Math.IEEEremainder(r[2] - aimH, 360.0));
            boolean onAim = Math.hypot(r[0] - aim[0], r[1] - aim[1]) < AIM_IN && dh < AIM_DEG;
            double now = t();
            if (onAim) onAimS += now - lastT; else onAimS = 0;
            lastT = now;
            if (tagAim && onAim && onAimS >= TAG_SETTLE_S && robot.limelight.isNewFrame()
                    && robot.limelight.hasFreshResult()) {
                double e = tagAimErrorDeg(aim == SHOOT_SECOND);
                if (!Double.isNaN(e)) {
                    tagSeen = true;
                    tagLog.append(String.format("%.1f:%.1f>%.1f ", t(), e, aimH));
                    tagOk = Math.abs(e) <= TAG_TOL_DEG || tagTurns >= TAG_MAX_TURNS;
                    if (!tagOk) {
                        tagTurns++;
                        double off = Math.IEEEremainder(r[2] + TAG_SIGN * e - aim[2], 360.0);
                        aimH = aim[2] + Math.max(-TAG_MAX_DEG, Math.min(TAG_MAX_DEG, off));
                        follower.hold(pose(new double[]{aim[0], aim[1], aimH}));
                        onAimS = 0;
                    }
                }
            }
            if (look && onAim && robot.limelight.isNewFrame() && robot.limelight.hasFreshResult()) {
                int n = 0;
                for (int id : ids) if (robot.limelight.seesTag(id)) n++;
                int m = 0;                               // any other CELL tag (ours or the other alliance's)
                for (int id = 30; id <= 45; id++) if (!contains(ids, id) && robot.limelight.seesTag(id)) m++;
                frames++; best = Math.max(best, n); otherBest = Math.max(otherBest, m);
                lookFrames = frames; lookBest = best;
                if (best >= UP_TAGS) { confirmed = true; suspect = -1; }
            }
            // Down only when the camera is seeing tags, just none of this CELL's (Joaquin, 18-dec: no tag at all is a
            // blind camera - glare, exposure, a robot in the way, no fresh frame; robot, 18-dec, blue SHOOT_SECOND read
            // "look 0/0" and fell back - so it fires at the planned CELL). Any other HIVE tag counts as proof, not only
            // our other CELL's: from SHOOT_SECOND the first CELL is out of view (twin, 19-dec: with only our other CELL's
            // tags, a short TIP 1 never fell back and the AUTO made 0 TIPs instead of 1).
            boolean down = look && best == 0 && otherBest >= UP_TAGS && onAimS >= LOOK_DOWN_S
                    && t() - lastVolleyEnd >= TIP_SETTLE_S && robot.limelight.isConnected();
            if (down) return -1;
            boolean settledLook = !look || best >= UP_TAGS || !robot.limelight.isConnected()
                    || (onAimS >= (best > 0 ? LOOK_S : LOOK_DOWN_S) && t() - lastVolleyEnd >= TIP_SETTLE_S);
            boolean tagsAgree = !tagAim || tagOk || !tagSeen;
            if (onAim && robot.shooter.isAtTargetRPM() && settledLook && tagsAgree) {
                if (settled < 0) settled = w.seconds();
                if (w.seconds() - settled >= SETTLE_S) break;
            } else settled = -1;
            if (w.seconds() >= SPINUP_S + (look ? TIP_SETTLE_S : 0.0)) break;   // bounded: fire anyway
        }
        double target_rpm = robot.shooter.getTargetRPM(), minRpm = target_rpm;
        // Fic, 18-dec (robot): the gate sinks under the loaded balls and does not come back; a short outtake pulse
        // frees it. Same pulse as FicAutoShoot's (Panels), before the gate opens.
        if (FicAutoShoot.UNJAM_PULSE_S > 0.0) {
            robot.intake.intakeOut();
            ElapsedTime pulse = new ElapsedTime();
            while (opModeIsActive() && pulse.seconds() < FicAutoShoot.UNJAM_PULSE_S) loop("pulse");
            robot.intake.stop();
        }
        robot.gate.open();
        // Robot, 17-dec: opening the gate and pushing at once jammed the balls against the half-open gate (drops of
        // 857-1071 rpm); the indexer waits FicAutoShoot.GATE_LEAD_S (Panels) with the gate opening, then pushes. The
        // feed window below starts at the push.
        robot.intake.stop();
        ElapsedTime lead = new ElapsedTime();
        while (opModeIsActive() && lead.seconds() < FicAutoShoot.GATE_LEAD_S) loop("lead");
        robot.intake.intakeIn();
        volleys++;
        // All of them: FEED_S. Fewer: close so the gate stops the next one (see GATE_PASS_S).
        // The gate must be back under half stroke between ball `balls` and the next: a close before the full stroke
        // (2 GATE_PASS_S) takes as long to get back as it opened past half; after it, GATE_PASS_S.
        double between = GATE_PASS_S + BALL_EVERY_S * (balls - 0.5);
        // The partial close is timed from the gate's open command (ball k passes ~GATE_PASS_S + (k - 1) BALL_EVERY_S
        // after it), and the feed window starts GATE_LEAD_S later, at the push: without that offset one more ball got
        // through (twin, 19-dec: 3 asked, 4 left in 5 of 5 runs; 2 asked, 3 left).
        double feed = balls >= carried ? FEED_S
                : Math.max(0.0, Math.max(between / 2 + GATE_PASS_S / 2, between - GATE_PASS_S) - FicAutoShoot.GATE_LEAD_S);
        ElapsedTime f = new ElapsedTime();
        // A full volley is paced like AutoShoot's burst (PACED_VOLLEYS): the indexer holds while a ball is in the wheel
        // and pushes again once the wheel is back, so every ball leaves at the same RPM (robot, 17-dec: the 4th ball 1.24 s after the push, p90 1.46).
        BurstPacer pacer = FicBotConstants.Auto.PACED_VOLLEYS && balls >= carried ? new BurstPacer() : null;
        boolean feeding = true;
        // Count the balls by their dips: one leaving drops the flywheel BALL_DIP_RPM or more below the running peak;
        // the next can only come BALL_REARM_S later (the gate passes one every BALL_EVERY_S).
        double peak = robot.shooter.getCurrentRPM(), lastDip = -1.0;
        int dips = 0;
        while (opModeIsActive() && (pacer != null ? !pacer.done(f.seconds()) : f.seconds() < feed)) {
            loop("feed");
            double rpm = robot.shooter.getCurrentRPM(), now = f.seconds();
            if (pacer != null) {
                boolean push = pacer.update(now, robot.shooter.getRPMError());
                if (push != feeding) {
                    if (push) robot.intake.intakeIn(); else robot.intake.stop();
                    feeding = push;
                }
            }
            minRpm = Math.min(minRpm, rpm);
            boolean armed = lastDip < 0 || now - lastDip >= BALL_REARM_S;
            if (armed && peak - rpm >= BALL_DIP_RPM) { dips++; lastDip = now; peak = rpm; }
            else if (armed) peak = Math.max(peak, rpm);
            else peak = rpm;
        }
        robot.gate.close();
        robot.intake.stop();
        // A partial volley closes the gate before its last ball has left the shooter (twin: ball k leaves ~GATE_PASS_S +
        // (k - 1) BALL_EVERY_S after the open): hold the aim until it has, or the robot drives off under it (twin, 14-dic:
        // the 3rd of 3 missed in 3 of 3 runs).
        double lastOut = GATE_PASS_S + BALL_EVERY_S * balls + 0.1;
        // (opModeIsActive() last: in the simulator every call is a 20 ms control tick, and a full volley must not pay one.)
        while (balls < BALLS_PER_VOLLEY && f.seconds() < lastOut && opModeIsActive()) loop("feed");
        lastVolleyEnd = t();
        int fired = target_rpm - minRpm > FIRE_DIP_RPM ? Math.min(balls, carried) : 0;
        // A jammed or empty intake: believe the dips, not the count loaded. The last ball's dip can come after the feed
        // window (twin: the 4th leaves ~1.0 s after the gate opens), so a count one short is not a missing ball.
        if (fired > 0 && dips + 1 < fired) {
            event = "volley " + volleys + ": " + dips + " dips, " + (dips + 1) + " of " + fired + " fired";
            fired = dips + 1;
            carried = fired;
        }
        int c = first ? 0 : 1;
        firstUp = first;
        inCell[c] += fired;
        carried -= fired;
        if (fired == 0) { event = "volley " + volleys + ": nothing fired"; carried = 0; }
        if (inCell[c] >= need[c]) countTip(c);
        return fired;
    }

    /** Chassis only: the volley with no shooter, gate, intake or camera. Holds the aim pose until the robot has been on
     *  it (AIM_IN, AIM_DEG) for SETTLE_S, at most the real volley's bound (SPINUP_S + TIP_SETTLE_S), then counts the
     *  balls as if all `balls` had left: no flywheel dips here, and a volley that "fired nothing" would stop the belief
     *  (the next volleys would go to the wrong CELL). Never reads a CELL down, so no fallback. */
    private int holdAim(double[] aim, boolean first, int balls) {
        if (!skipping) {
            follower.hold(pose(aim));
            ElapsedTime w = new ElapsedTime();
            double settled = -1;
            while (opModeIsActive() && w.seconds() < SPINUP_S + TIP_SETTLE_S) {
                loop("aim");
                double[] r = red(follower.pose());
                double dh = Math.abs(Math.IEEEremainder(r[2] - aim[2], 360.0));
                if (Math.hypot(r[0] - aim[0], r[1] - aim[1]) < AIM_IN && dh < AIM_DEG) {
                    if (settled < 0) settled = w.seconds();
                    if (w.seconds() - settled >= SETTLE_S) break;
                } else settled = -1;
            }
        }
        volleys++;
        lastVolleyEnd = t();
        int fired = Math.min(balls, carried), c = first ? 0 : 1;
        firstUp = first;
        inCell[c] += fired;
        carried -= fired;
        if (inCell[c] >= need[c]) countTip(c);
        return fired;
    }

    /** Watch for the CELL `c` (true = first) during the next pickup: every fresh camera frame from TIP_SETTLE_S after
     *  the last volley that shows >= UP_TAGS of that CELL's tags is timed (FLOWER far press pose: 4 of the second CELL's
     *  tags when it is up, none when it is down; sim). */
    protected void watch(boolean c) {
        watchCell = c ? 0 : 1; watchUpT = -10.0;
    }

    /** Spare after a watched pickup: if the CELL `c` it believed it had tipped was still seen up at the end of the
     *  pickup (a frame with >= UP_TAGS of its tags in the last WATCH_RECENT_S; a CELL that tips stops showing them),
     *  that TIP did not happen. The belief goes back to "c is up, one short" and the next shoot() goes there with the
     *  load (its own look still checks it: a wrong "up" ends in the normal fallback). Nothing seen: the route goes on. */
    protected void spareIfStillUp(boolean c) {
        int ci = c ? 0 : 1;
        boolean seenUp = watchCell == ci && t() - watchUpT <= WATCH_RECENT_S;
        watchCell = -1;
        if (!seenUp || firstUp == c || carried == 0 || suspect != ci) return;
        fallbacks++;
        event = "spare: " + (c ? "FIRST" : "SECOND") + " still up";
        firstUp = c;
        need[ci] = suspectNeed; inCell[ci] = need[ci] - 1;
        inCell[1 - ci] = 0; need[1 - ci] = TIP_NEED;
        suspect = -1;
    }

    /** SHORT_TIP_CHECK: watch over the end of the next pull() whether the CELL `c` (true = first) has risen. */
    protected void watchRise(boolean c) {
        riseCell = c ? 0 : 1; riseFromT = 1e9; riseUpT = -10.0;
    }

    /** After a watched pull: true when the CELL watched did not show it had risen, so the TIP we counted into the other
     *  one (still a suspect: no look has seen it) did not happen. The belief goes back to "that CELL is up, one short",
     *  so the next shoot() takes the load there (its own look still checks it: a wrong call ends in the normal
     *  fallback). Camera disconnected, nothing counted, or that TIP already seen: false, the route goes on. */
    protected boolean shortTipSeen() {
        int w = riseCell;
        riseCell = -1;
        if (!shortTipCheck || w < 0 || suspect != 1 - w || carried == 0 || riseFromT > t()
                || !robot.limelight.isConnected() || riseUpT >= riseFromT) return false;
        int s = suspect;
        fallbacks++;
        event = "short: " + (s == 0 ? "FIRST" : "SECOND") + " did not TIP -> " + (s == 0 ? "FIRST" : "SECOND");
        firstUp = s == 0;
        need[s] = suspectNeed; inCell[s] = need[s] - 1;
        inCell[1 - s] = 0; need[1 - s] = TIP_NEED;
        suspect = -1;
        return true;
    }

    /** Counted as a TIP of CELL c: the other one rises, empty. Kept as a suspect until the camera sees it. */
    private void countTip(int c) {
        firstUp = c == 1; confirmed = false;
        suspect = c; suspectIn = inCell[c]; suspectNeed = need[c];
        inCell[c] = 0; need[c] = TIP_NEED;
        inCell[1 - c] = 0; need[1 - c] = TIP_NEED;
    }

    /** PLAYOFFS and QUALIS: is a TIP of the CELL believed up still reachable with `ballsComing` more POLLEN? A TIP is 20
     *  and PARK 5: a pickup is worth it when P(TIP) > 0.25. With enough balls the routes' measured P is above that.
     *  With the balls short, the only way to a TIP is that the last counted TIP did not happen (the shot pose's look
     *  then finds that CELL one short): measured P ~0.23 for TIP 2 (28 of 120 R2 runs, sim), so it
     *  parks instead. */
    protected boolean tipReachable(int ballsComing) {
        int c = firstUp ? 0 : 1;
        return need[c] - inCell[c] <= ballsComing;
    }

    /** A pickup is worth it when its volley still opens before LAST_RELEASE_S (QUALIS: and PARK still fits after it) and
     *  a TIP is reachable with the `ballsComing` POLLEN of this and the later pickups. The pickup starts at `start`,
     *  works `workS` and ends at `end`; the volley is at the CELL believed up. */
    protected boolean worth(double[] start, double workS, double[] end, int ballsComing) {
        return inTime(start, workS, end) && tipReachable(ballsComing);
    }

    /** The time half of worth(): the pickup's volley still opens before LAST_RELEASE_S (QUALIS: with PARK after it). */
    protected boolean inTime(double[] start, double workS, double[] end) {
        if (chassisOnly) return true;
        return inTime(start, workS, end, firstUp);
    }

    protected boolean inTime(double[] start, double workS, double[] end, boolean first) {
        double[] aim = aimFor(first);
        double toVolley = travelS(red(follower.pose()), start) + workS + travelS(end, aim);
        return t() + toVolley + SETTLE_S + LOOK_S <= LAST_RELEASE_S && fits(toVolley + VOLLEY_S, aim);
    }

    /** PLAYOFFS, after a short TIP was seen early and completed: the GARDEN for the CELL that rose, with no TIP in reach
     *  (its 4 POLLEN stay there for TELEOP), when its volley still opens in time. */
    protected boolean worthGardenForTeleop() {
        return mode == Mode.PLAYOFFS && inTime(GARDEN_PRE, CREEP_S + DWELL_S, new double[]{GARDEN_PRE[0], GARDEN_STOP_Y_IN + 1.5, 270.0});
    }

    /** worth() for a FLOWER pull (pull()). */
    protected boolean worthPull(double[] at, int ballsComing) {
        return worth(beforeFlower(at), pullSeconds(), at, ballsComing);
    }

    protected double[] beforeFlower(double[] at) {
        double h = Math.toRadians(at[2]);
        return new double[]{at[0] - PRE_FLOWER_IN * Math.cos(h), at[1] - PRE_FLOWER_IN * Math.sin(h), at[2]};
    }

    /** worth() for the GARDEN (garden()). From the first CELL's shot pose (R1's TIP 3) it uses the measured cycle,
     *  GARDEN_CYCLE_S, instead of the straight-line estimate, which was ~1 s long and skipped GARDENs that fit. */
    protected boolean worthGarden(int ballsComing) {
        if (chassisOnly) return tipReachable(ballsComing);
        double[] here = red(follower.pose()), aim = aimFor(firstUp);
        if (firstUp && aim == SHOOT_FIRST && Math.hypot(here[0] - aim[0], here[1] - aim[1]) < 6.0)
            return t() + GARDEN_CYCLE_S <= LAST_RELEASE_S && fits(GARDEN_CYCLE_S + VOLLEY_S, aim) && tipReachable(ballsComing);
        return worth(GARDEN_PRE, CREEP_S + DWELL_S, new double[]{GARDEN_PRE[0], GARDEN_STOP_Y_IN + 1.5, 270.0}, ballsComing);
    }

    /** Nose-in pickup of a line of balls against a wall or the partner: creep forward with the intake on, holding the
     *  heading, until the centre passes the stop coordinate (RED x if alongX, else RED y; dir +1 = passing it upward,
     *  -1 = downward), the robot stalls, or timeoutS; then dwell. */
    protected void creep(boolean alongX, double stopIn, int dir, double timeoutS) {
        creep(alongX, stopIn, dir, timeoutS, 0.0);
    }

    /** creep() with a constant robot-centric strafe (+ = left): the GARDEN passes push the robot sideways into the side
     *  wall while they creep in, so it rides the wall whatever the odometry believes. */
    protected void creep(boolean alongX, double stopIn, int dir, double timeoutS, double strafe) {
        if (skipping) return;
        // Shed the speed the approach carries first: it reached the wall at ~0.9-1.1 m/s and stopped at ~40 m/s^2 (sim).
        follower.hold(follower.pose());
        ElapsedTime s = new ElapsedTime();
        while (opModeIsActive() && s.seconds() < SETTLE_MAX_S
                && Math.hypot(follower.velocity().vx, follower.velocity().vy) > SETTLE_IN_PER_S) loop("settle");
        if (!chassisOnly) robot.intake.intakeIn();
        double[] target = red(follower.pose());
        double heading = Math.toRadians(target[2]);
        ElapsedTime w = new ElapsedTime(), still = new ElapsedTime();
        double[] last = target;
        while (opModeIsActive() && w.seconds() < timeoutS) {
            double[] r = red(follower.pose());
            if (((alongX ? r[0] : r[1]) - stopIn) * dir >= 0) break;
            if (Math.hypot(r[0] - last[0], r[1] - last[1]) > STALL_IN) { last = r; still.reset(); }
            else if (w.seconds() > 0.3 && still.seconds() > STALL_S) break;
            double err = Math.atan2(Math.sin(heading - Math.toRadians(r[2])), Math.cos(heading - Math.toRadians(r[2])));
            follower.manual(CREEP_POWER, strafe, Math.max(-0.3, Math.min(0.3, HEADING_KP * err)));
            loop("creep");
        }
        follower.hold(follower.pose());
        ElapsedTime d = new ElapsedTime();
        while (opModeIsActive() && d.seconds() < DWELL_S) loop("dwell");
        robot.intake.stop();
    }

    /** To a pose 0.5 in from the side wall (x ~ 8.5-9.5 in): first, already square, to WALL_GAP_IN farther out, then a
     *  short leg in. Coming straight at it, the robot still turning or overshooting hit the wall at ~1 m/s (sim). */
    protected void approachWall(double[] at, double timeoutS) {
        double[] out = {at[0] + WALL_GAP_IN, at[1], at[2]};
        travel(pose(out), timeoutS);       // a short leg turns over its whole length; a long one by the lane
        drive(pose(at), 1.0);
    }

    /** The partner's 4 pre-loads, wherever the init selection says they are. Ends at the pickup, ready for chainOut(). */
    protected void partnerPickup() {
        carried = BALLS_PER_VOLLEY;
        if (layout() == Layout.COLUMN_FRONT) {
            double[] f = red(follower.pose()), g = {COLUMN_FRONT_PRE_X, COLUMN_TOP_Y, 180.0};
            if (f[1] < COLUMN_FRONT_LANE_Y - 30.0) {
                double[] in = {LANE_X_IN, f[1] + Math.copySign(laneIn(f, g), g[1] - f[1]), 180.0};
                chain(4.5, in, new double[]{LANE_X_IN, COLUMN_FRONT_LANE_Y, 180.0},
                        new double[]{COLUMN_FRONT_OUT_X, COLUMN_FRONT_OUT_Y, 180.0},
                        new double[]{COLUMN_FRONT_OUT_X, COLUMN_TOP_Y, 180.0}, g);
            } else travel(pose(g), 4.5);
            creep(true, COLUMN_FRONT_STOP_X, -1, 2.5);
            return;
        }
        if (layout() == Layout.COLUMN_PASS) {
            travel(pose(new double[]{COLUMN_PASS_X, COLUMN_PASS_PRE_Y, 90.0}), 4.5);
            creep(false, COLUMN_PASS_STOP_Y, +1, 3.0);
            return;
        }
        switch (partner) {
            case TOP:
                approachWall(new double[]{PARTNER_PICK_X, PARTNER_FAR_PRE_Y, 90.0}, 4.5);
                creep(false, PARTNER_FAR_STOP_Y, +1, 2.5);
                break;
            case BOTTOM:
                approachWall(new double[]{PARTNER_PICK_X, PARTNER_NEAR_PRE_Y, 270.0}, 4.5);
                creep(false, PARTNER_NEAR_STOP_Y, -1, 2.5);
                break;
            default:
                // Stop in the lane short of the pick-up, then in: at full speed the lane leg ends up to ~3 in off and
                // overshoots ~2.6 in; carried round a corner it overshoots too.
                travel(pose(new double[]{LANE_X_IN, LZ_MID_Y - LZ_LANE_OFFSET_IN, 180.0}), 3.0);
                drive(pose(new double[]{LZ_PRE_X, LZ_MID_Y, 180.0}), 1.0);
                creep(true, LZ_STOP_X_IN, -1, CREEP_S);
        }
    }

    /** From the partner pick-up to `to` (RED) as one path, first straight away from the wall or the partner so the turn
     *  does not sweep it. */
    protected void leavePartnerPickup(double timeoutS) {
        double[] to = aimFor(firstUp);
        double[] r = red(follower.pose());
        double[] out;
        if (layout() == Layout.COLUMN_FRONT) out = new double[]{r[0] + PARTNER_BACKOFF_IN, r[1], 180.0};
        else if (partner == Partner.NONE) out = new double[]{LZ_EXIT_X_IN, r[1], 180.0};
        else if (partner == Partner.TOP) out = new double[]{r[0], r[1] - PARTNER_BACKOFF_IN, 90.0};
        else out = new double[]{r[0], r[1] + PARTNER_BACKOFF_IN, 270.0};
        chain(timeoutS, out, to);
    }

    /** Presses the intake on a FLOWER's base, square and slow, and pulls for FLOWER_PRESS_S (FLOWER_PULL_S in all).
     *  No pose reset at the contact: the pods measure
     *  the push (twin: < 1 in drift over the whole AUTO without one), and a wrong contact constant cost 1 in. */
    protected void pull(double[] at) {
        double[] pre = beforeFlower(at);
        travelLinedUp(pre, 1.5 * travelS(red(follower.pose()), pre) + 1.0);
        if (riseCell >= 0) riseFromT = t() + pullSeconds() - SHORT_WINDOW_S;
        if (!chassisOnly) robot.intake.intakeIn();
        carried = BALLS_PER_VOLLEY;
        if (skipping) return;
        boolean scoop = usesScoop();
        follower.hold(pose(pre));             // squares up while the pala goes down
        if (scoop) {
            // Down at the pre point, not on the way: down, the bar reaches ~0.16 m past the front.
            robot.scoop.deploy();
            ElapsedTime d = new ElapsedTime();
            while (opModeIsActive() && d.seconds() < FicBotConstants.FlowerPickup.DEPLOY_S) loop("scoop down");
        }
        square(pre);
        // Without the pala the intake pulls on the base for FLOWER_PRESS_S. With it, the drive in stops at the contact
        // and the pala's maneuver (FlowerPickup, Panels) takes over: push, unjam, back out, up, collect, tail.
        pressSoftly(at, scoop, scoop ? 0.0 : FLOWER_PRESS_S);
        if (scoop) scoopFromContact(at);
        robot.intake.stop();
        // No back-off to the pre point: both shot spots lie away from the FLOWER's base, so the next leg starts here
        // (with the pala too: its collect leg ends close to the base again).
    }

    /** At the pre point: hold it until the heading is within AUTO_SQUARE_DEG of the FLOWER's and the robot has stopped
     *  (under SETTLE_IN_PER_S), at most AUTO_SQUARE_MAX_S, so the intake meets the FLOWER parallel to the frame. */
    protected void square(double[] pre) {
        ElapsedTime s = new ElapsedTime();
        while (opModeIsActive() && s.seconds() < FicBotConstants.FlowerPickup.AUTO_SQUARE_MAX_S) {
            double err = Math.abs(headingErrorRad(pre[2]));
            double v = Math.hypot(follower.velocity().vx, follower.velocity().vy);
            if (Math.toDegrees(err) < FicBotConstants.FlowerPickup.AUTO_SQUARE_DEG && v < SETTLE_IN_PER_S) break;
            loop("square");
        }
    }

    /** Drives straight in on the FLOWER's line (heading and side held) at FicBotConstants.FlowerPickup.CONTACT_POWER,
     *  then at PUSH_POWER for pressS once stopped on the base or FLOWER_PRESS_PAST_IN past the pose (0 = return at the
     *  contact, for the pala's maneuver). The pre
     *  point is already inside the contact zone: the front meets the base ~7.5 in after it, and from APPROACH_POWER the
     *  robot did not slow down in time (0.47 to 0.36 m/s in the last 0.12 m, twin, 18-dic). This replaces a Pedro path
     *  to 3 in past the FLOWER, which hit it at 0.73 m/s (median, max 0.95) at the front (twin, 18-dic). */
    protected void pressSoftly(double[] at, boolean scoop, double pressS) {
        double h = Math.toRadians(at[2]), c = Math.cos(h), sn = Math.sin(h);
        double contactIn = -FLOWER_FRONT_SHORT_IN - (scoop ? FicBotConstants.FlowerPickup.PALA_REACH_M / 0.0254 : 0.0);
        double pressFrom = -1.0;              // pressing since (s of w), once stopped on the base or past the pose
        double[] last = red(follower.pose());
        ElapsedTime w = new ElapsedTime(), still = new ElapsedTime();
        while (opModeIsActive() && (pressFrom < 0.0 || w.seconds() - pressFrom < pressS)) {
            double[] r = red(follower.pose());
            double along = (r[0] - at[0]) * c + (r[1] - at[1]) * sn;
            double side = -(r[0] - at[0]) * sn + (r[1] - at[1]) * c;                // + = left of the line
            if (Math.hypot(r[0] - last[0], r[1] - last[1]) > STALL_IN) { last = r; still.reset(); }
            // Stopped counts as the contact only near where the base (or the pala's bar) should be, odometry error
            // included: stalled short of it on the carpet, it keeps CONTACT_POWER until the reach cap.
            boolean stopped = w.seconds() > 0.3 && still.seconds() > STALL_S && along >= contactIn - CONTACT_TOLERANCE_IN;
            if (pressFrom < 0.0 && stopped) pressFrom = w.seconds() - still.seconds();    // from when it stopped
            if (pressFrom < 0.0 && (along >= FLOWER_PRESS_PAST_IN || w.seconds() > FLOWER_REACH_S + 0.5))
                pressFrom = w.seconds();
            boolean pressing = pressFrom >= 0.0;
            // Never past the press point: with no FLOWER there (FicR1Tramos, a missed FLOWER) the push would creep on.
            double forward = along >= FLOWER_PRESS_PAST_IN ? 0.0
                    : pressing ? FicBotConstants.FlowerPickup.PUSH_POWER : FicBotConstants.FlowerPickup.CONTACT_POWER;
            double max = FicBotConstants.FlowerPickup.AUTO_SIDE_MAX;
            double strafe = pressing ? 0.0 : Math.max(-max, Math.min(max, -FicBotConstants.FlowerPickup.AUTO_SIDE_KP * side));
            double turn = Math.max(-0.3, Math.min(0.3, HEADING_KP * headingErrorRad(at[2])));
            follower.manual(forward, strafe, turn);
            loop(pressing ? "pull" : "approach");
        }
        follower.hold(follower.pose());
    }

    /** With the pala down at the contact: the legs of FlowerScoopManeuver.fromContact (pala A), straight on the
     *  FLOWER's line with the heading held, so FlowerPickup's push, unjam, back-out, stow, collect and tail values
     *  (Panels) tune the AUTO as they tune the pala test and the TeleOp. The intake keeps running. No forward drive past
     *  FLOWER_PRESS_PAST_IN, as in pressSoftly. */
    protected void scoopFromContact(double[] at) {
        double h = Math.toRadians(at[2]), c = Math.cos(h), sn = Math.sin(h);
        FlowerScoopManeuver maneuver = FlowerScoopManeuver.fromContact(false);
        ElapsedTime t = new ElapsedTime();
        FlowerScoopManeuver.Leg leg;
        while (opModeIsActive() && (leg = maneuver.update(t.seconds())) != null) {
            if (leg.palaDown) robot.scoop.deploy(); else robot.scoop.stow();
            double[] r = red(follower.pose());
            double along = (r[0] - at[0]) * c + (r[1] - at[1]) * sn;
            double forward = leg.forward > 0.0 && along >= FLOWER_PRESS_PAST_IN ? 0.0 : leg.forward;
            double turn = Math.max(-0.3, Math.min(0.3, HEADING_KP * headingErrorRad(at[2])));
            follower.manual(forward, 0.0, turn);
            loop("pala " + leg.name);
        }
        robot.scoop.stow();
        follower.hold(follower.pose());
    }

    /** Time a FLOWER pull takes from the pre point, with the current Panels values (worth(), inTime(), riseFromT).
     *  Without the pala FLOWER_PULL_S; with it the pala's deploy, the squaring cap, the reach and the maneuver's legs
     *  from the contact (FlowerScoopManeuver.afterContactSeconds). */
    protected double pullSeconds() {
        if (!usesScoop()) return FLOWER_PULL_S;
        return FicBotConstants.FlowerPickup.DEPLOY_S + FicBotConstants.FlowerPickup.AUTO_SQUARE_MAX_S
                + FLOWER_REACH_S + FlowerScoopManeuver.afterContactSeconds(false);
    }

    /** Target heading (RED degrees) minus the robot's, wrapped to [-pi, pi]. */
    protected double headingErrorRad(double redDeg) {
        double e = Math.toRadians(redDeg - red(follower.pose())[2]);
        return Math.atan2(Math.sin(e), Math.cos(e));
    }

    /** pull() lowers the pala (FicBotConstants.Scoop.USE_IN_AUTO, Panels). */
    protected boolean usesScoop() {
        return !chassisOnly && FicBotConstants.Scoop.USE_IN_AUTO;
    }

    /** The GARDEN's 4 POLLEN against the audience wall. */
    protected void garden() {
        carried = BALLS_PER_VOLLEY;
        approachWall(GARDEN_PRE, 2.0);
        creep(false, GARDEN_STOP_Y_IN, -1, CREEP_S);
    }
}
