package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.FicPedroConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot 3-TIP AUTO for the case where our partner does no AUTO: it parks at one end of our LOADING ZONE and leaves its
 * 4 pre-loads in it.
 *
 * Budget: the pre-load TIPs the first CELL (it starts with 3 NECTAR). After that each CELL is empty and needs 8 POLLEN,
 * so TIPs 2 and 3 take every POLLEN on our half: partner pre-loads + far FLOWER into the second CELL, side FLOWER +
 * GARDEN into the first. The Fic holds 4 and has no ball sensors, so pickups are timed. A TIP that finishes before
 * TELEOP counts as AUTO (manual TU09 10.4.B), so the last volley only has to leave before 30 s; our PARK (5) only if
 * time is left after it (a TIP is 20).
 *
 * Poses are Pedro inches for RED (origin at the red audience-side corner); BLUE is the point reflection through the
 * field centre. Heading = direction of the front (intake); the shooter is at the rear.
 */
public abstract class FicThreeTipAuto extends LinearOpMode {
    public static final double FIELD_CENTER_IN = 70.587;
    public static final double AUTO_S = 30.0;

    // RED poses: x, y (inches), heading (deg).
    /** Squared against the audience wall, as FicPreloadAuto. */
    static final double[] START = {24.84, 8.46, 270.0};
    /** 1.0 m from the first CELL's mouth at bearing 225 deg (the shot table's spot). */
    static final double[] SHOOT_FIRST = {24.84, 22.04, 225.0};
    /** 1.0 m from the second CELL at bearing 135 deg: the mirror of SHOOT_FIRST about the field's mid line (the CELLs
     *  are mirrored), between the LOADING ZONE and the far FLOWER, clear of a partner parked at the top end. */
    static final double[] SHOOT_SECOND = {30.0, 113.9, 135.0};
    /** Partner pre-loads: 4 POLLEN against the side wall at the LOADING ZONE's middle, x 1.4 in, y ~100.3..111.3 in
     *  [supuesto: twin staging; the partner's drive team places them]. Nose in, the body (+-8.4 in) kept ~2 in off the
     *  partner's end; the intake catches +-7.3 in around the centre. */
    static final double LZ_Y_PARTNER_TOP = 105.0, LZ_Y_PARTNER_BOTTOM = 107.0;
    static final double LZ_PRE_X = 16.0;
    static final double LZ_STOP_X_IN = 7.0;      // past the wall (centre 8.45 in at contact): the stall ends the creep
    /** Back straight out of the LOADING ZONE to this x before turning: a turn in place there sweeps the partner. */
    static final double LZ_EXIT_X_IN = 20.0;
    static final double LZ_LANE_OFFSET_IN = 4.0;
    /** GARDEN: 4 POLLEN against the audience wall, y 1.4 in, x 1.4..10.0 in. Nose in. */
    static final double[] GARDEN_PRE = {8.5, 14.0, 270.0};
    static final double GARDEN_STOP_Y_IN = 7.0;  // past the wall: the stall ends the creep
    /** FLOWER presses: targets past the contact so the body keeps pushing the base [twin: contact at y 127.7 / x 13.4 in
     *  with the Fic body; measure on the field]. */
    static final double[] FLOWER_FAR = {47.19, 128.2, 90.0};
    static final double[] FLOWER_SIDE = {12.8, 47.19, 180.0};
    static final double PRE_FLOWER_IN = 8.0;
    /** PARK: overlap the LOADING ZONE (x < 11.48 in) from the field side, between the partner and the pre-load spot. */
    static final double[] PARK = {19.0, 105.9, 180.0};
    /** Lane for long legs between the bottom and the top of our half: clear of the side FLOWER, the HIVE frame (x 45.9)
     *  and a partner parked at the bottom end of the LOADING ZONE (box to x ~15.2) while the robot turns (+-11.9 in at
     *  45 deg). At 25 the turning body caught the partner's corner. */
    static final double LANE_X_IN = 28.0;

    static final double RPM = 2090.0;           // 1.0 m, as FicBotConstants.Auto.PRELOAD_RPM (3.6)
    static final double SPINUP_S = 1.5, SETTLE_S = 0.15, FEED_S = 1.0;   // the 4th ball leaves ~0.87 s after the gate opens (twin)
    static final double CREEP_POWER = 0.30, CREEP_S = 1.8, HEADING_KP = 1.5;
    /** At the wall: stopped when it moves under STALL_IN in STALL_S (odometry can be 2-3 in off after the lane, so the
     *  stop is not a pose). The dwell covers one retry of a ball the intake missed (it comes back ~0.5 s later). */
    static final double STALL_IN = 0.15, STALL_S = 0.15, DWELL_S = 0.6;
    static final double FLOWER_PULL_S = 3.2;    // reach the base, then 4 POLLEN at ~0.5 s each (2.6 s gave 3 in the twin)
    /** No volley opens after this: nothing would leave before the robot is disabled. Balls that land after the TIP count
     *  is out of reach still stay in the CELL for TELEOP. */
    static final double LAST_RELEASE_S = 29.6;
    static final double PARK_TRAVEL_S = 2.5;
    static final double AIM_IN = 1.0, AIM_DEG = 1.5;   // on the aim pose before a volley

    protected abstract boolean isBlue();

    private FicBotContainer robot;
    private Follower follower;
    private final ElapsedTime clock = new ElapsedTime();
    private String step = "init";
    /** Where our partner parks in our LOADING ZONE: the drive team sets it in init (dpad up = top end, down = bottom). */
    private boolean partnerTop = true;
    private int volleys = 0;

    private Pose pose(double[] p) {
        PoseFactory f = PoseFactory.degrees();
        if (!isBlue()) return f.of(p[0], p[1], p[2]);
        return f.of(2 * FIELD_CENTER_IN - p[0], 2 * FIELD_CENTER_IN - p[1], (p[2] + 180.0) % 360.0);
    }

    /** This alliance's pose, back in RED coordinates. */
    private double[] red(Pose q) {
        double h = Math.toDegrees(q.heading());
        if (!isBlue()) return new double[]{q.x(), q.y(), h};
        return new double[]{2 * FIELD_CENTER_IN - q.x(), 2 * FIELD_CENTER_IN - q.y(), h - 180.0};
    }

    private double t() { return clock.seconds(); }

    @Override
    public void runOpMode() {
        robot = new FicBotContainer(hardwareMap);
        follower = FicPedroConstants.create(hardwareMap);
        follower.setPose(pose(START));
        follower.update();
        try {
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.dpad_up) partnerTop = true;
                if (gamepad1.dpad_down) partnerTop = false;
                telemetry.addData("init", "3 TIPs; partner parked at the %s of our LOADING ZONE (dpad up/down)",
                        partnerTop ? "TOP" : "BOTTOM");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            clock.reset();
            robot.shooter.setTargetRPM(RPM);        // the flywheel stays at speed the whole AUTO

            // TIP 1: pre-loads into the first CELL.
            step = "shoot 1";
            drive(pose(SHOOT_FIRST), 2.0);
            volley(SHOOT_FIRST);

            // TIP 2: partner pre-loads, then the far FLOWER, into the second CELL.
            step = "loading zone";
            // Stop in the lane LZ_LANE_OFFSET_IN short of the pick-up on the side away from the partner, then in: at full
            // speed the lane leg ends up to ~3 in off and overshoots ~2.6 in, which carried the robot into a partner at
            // the top end; carried round a corner it overshoots too.
            double lzY = partnerTop ? LZ_Y_PARTNER_TOP : LZ_Y_PARTNER_BOTTOM;
            travel(pose(new double[]{LANE_X_IN, lzY + (partnerTop ? -LZ_LANE_OFFSET_IN : LZ_LANE_OFFSET_IN), 180.0}), 3.0);
            drive(pose(new double[]{LZ_PRE_X, lzY, 180.0}), 1.0);
            creep(true, LZ_STOP_X_IN);
            step = "shoot 2a";
            double[] lz = red(follower.pose());
            chain(2.5, new double[]{LZ_EXIT_X_IN, lz[1], 180.0}, SHOOT_SECOND);
            volley(SHOOT_SECOND);
            step = "far flower";
            pull(FLOWER_FAR);
            step = "shoot 2b";
            drive(pose(SHOOT_SECOND), 2.0);
            volley(SHOOT_SECOND);

            // TIP 3: side FLOWER, then the GARDEN, into the first CELL (raised again after TIP 2).
            step = "side flower";
            pull(FLOWER_SIDE);
            step = "shoot 3a";
            travel(pose(SHOOT_FIRST), 2.5);
            volley(SHOOT_FIRST);
            step = "garden";
            drive(pose(GARDEN_PRE), 1.5);
            creep(false, GARDEN_STOP_Y_IN);
            step = "shoot 3b";
            drive(pose(SHOOT_FIRST), 1.5);
            volley(SHOOT_FIRST);

            // PARK if it still fits.
            robot.shooter.stop();
            if (AUTO_S - t() > PARK_TRAVEL_S) {
                step = "park";
                travel(pose(PARK), AUTO_S - t() - 0.2);
            }
            step = "done";
            follower.stop();
            while (opModeIsActive()) loop("done");
        } finally {
            robot.stopAll();
            follower.stop();
            follower.update();
        }
    }

    /** One control cycle: subsystems, follower, telemetry. */
    private void loop(String what) {
        robot.periodic();
        follower.update();
        double[] r = red(follower.pose());
        telemetry.addData("step", step);
        telemetry.addData("t", "%.2f", t());
        telemetry.addData("rpm", "%.0f", robot.shooter.getCurrentRPM());
        telemetry.addData("volleys", "%d", volleys);
        telemetry.addData("pose", "%.1f %.1f %.1f", r[0], r[1], r[2]);
        telemetry.update();
    }

    private void drive(Pose to, double timeoutS) {
        Pose from = follower.pose();
        follower.follow(Paths.line(from, to).linear(from, to));
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && w.seconds() < timeoutS) loop("drive");
    }

    /** Long legs between the bottom and the top of our half go up the lane: a straight line runs into the side FLOWER
     *  or the HIVE frame. */
    private void travel(Pose to, double timeoutS) {
        double[] f = red(follower.pose()), g = red(to);
        if (Math.abs(g[1] - f[1]) < 30.0) { drive(to, timeoutS); return; }
        // Into the lane and turned within the first 15 in, then straight along it: a turn spread over the whole leg
        // swept the robot's corner into a partner parked at the bottom end of the LOADING ZONE.
        double[] in = {LANE_X_IN, f[1] + Math.copySign(15.0, g[1] - f[1]), g[2]};
        double[] up = {LANE_X_IN, g[1], g[2]};
        if (Math.abs(g[0] - LANE_X_IN) < 1.0) chain(timeoutS, in, up);   // a zero-length last leg stalls the follower
        else chain(timeoutS, in, up, g);
    }

    /** Follows RED waypoints as one path (no stop at the corners), turning linearly to each waypoint's heading along
     *  its leg. */
    private void chain(double timeoutS, double[]... redPoints) {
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

    /** Holds the aim pose until the robot is on it and the flywheel is at speed (both bounded by SPINUP_S), opens the
     *  gate and feeds for FEED_S, closes it. Skipped after LAST_RELEASE_S. A path can end a few degrees off: at 1 m,
     *  5 deg puts the ball ~9 cm aside, so the hold finishes the turn before the gate opens. */
    private void volley(double[] aim) {
        if (t() > LAST_RELEASE_S) return;
        Pose target = pose(aim);
        follower.hold(target);
        ElapsedTime w = new ElapsedTime();
        double settled = -1;
        while (opModeIsActive() && w.seconds() < SPINUP_S && t() < LAST_RELEASE_S) {
            loop("aim");
            double[] r = red(follower.pose());
            double dh = Math.abs(Math.IEEEremainder(r[2] - aim[2], 360.0));
            boolean onAim = Math.hypot(r[0] - aim[0], r[1] - aim[1]) < AIM_IN && dh < AIM_DEG;
            if (onAim && robot.shooter.isAtTargetRPM()) { if (settled < 0) settled = w.seconds(); if (w.seconds() - settled >= SETTLE_S) break; }
            else settled = -1;
        }
        robot.gate.open();
        robot.intake.intakeIn();
        volleys++;
        ElapsedTime f = new ElapsedTime();
        while (opModeIsActive() && f.seconds() < FEED_S) loop("feed");
        robot.gate.close();
        robot.intake.stop();
    }

    /** Nose-in pickup of a line of balls against a wall: creep forward with the intake on, holding the heading, until
     *  the centre reaches the stop coordinate (RED x if alongX, else RED y), the robot stalls on the wall, or CREEP_S;
     *  then dwell. */
    private void creep(boolean alongX, double stopIn) {
        robot.intake.intakeIn();
        double[] target = red(follower.pose());
        double heading = Math.toRadians(target[2]);
        ElapsedTime w = new ElapsedTime(), still = new ElapsedTime();
        double[] last = target;
        while (opModeIsActive() && w.seconds() < CREEP_S) {
            double[] r = red(follower.pose());
            if ((alongX ? r[0] : r[1]) <= stopIn) break;
            if (Math.hypot(r[0] - last[0], r[1] - last[1]) > STALL_IN) { last = r; still.reset(); }
            else if (w.seconds() > 0.3 && still.seconds() > STALL_S) break;
            double err = Math.atan2(Math.sin(heading - Math.toRadians(r[2])), Math.cos(heading - Math.toRadians(r[2])));
            follower.manual(CREEP_POWER, 0, Math.max(-0.3, Math.min(0.3, HEADING_KP * err)));
            loop("creep");
        }
        follower.hold(follower.pose());
        ElapsedTime d = new ElapsedTime();
        while (opModeIsActive() && d.seconds() < DWELL_S) loop("dwell");
        robot.intake.stop();
    }

    /** Presses the intake on a FLOWER's base and pulls for FLOWER_PULL_S. No pose reset at the contact: the pods measure
     *  the push (twin: < 1 in drift over the whole AUTO without one), and a wrong contact constant cost 1 in. */
    private void pull(double[] at) {
        double h = Math.toRadians(at[2]);
        double[] pre = {at[0] - PRE_FLOWER_IN * Math.cos(h), at[1] - PRE_FLOWER_IN * Math.sin(h), at[2]};
        travel(pose(pre), 3.0);
        robot.intake.intakeIn();
        Pose press = pose(at);
        follower.follow(Paths.line(follower.pose(), press).constant(press));
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && w.seconds() < FLOWER_PULL_S) loop("pull");
        robot.intake.stop();
        // No back-off to the pre point: both shot spots lie away from the FLOWER's base, so the next leg starts here.
    }
}
