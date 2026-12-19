package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Fic Bot (26333, regional 2026-12-18) constants. The v1 robot keeps {@link LowAltitudeConstants}.
 *
 * <p>Device names have a single source in the team knowledge base; this class must request exactly those names
 * (the robot twin checks it). Every value marked [supuesto] is a placeholder until it is
 * measured on the robot or confirmed by Fic/Tupu.
 */
public final class FicBotConstants {

    /** Mecanum drive on the Control Hub. Directions follow the v1 robot [supuesto]. */
    public static final class Drivetrain {
        public static final String FRONT_LEFT_NAME = "lf";   // CH motor 0
        public static final String BACK_LEFT_NAME = "lr";    // CH motor 1
        public static final String BACK_RIGHT_NAME = "rr";   // CH motor 2
        public static final String FRONT_RIGHT_NAME = "rf";  // CH motor 3
        public static final String IMU_NAME = "imu";
        /**
         * Control Hub mounting: USB up, logo facing right (Joaquin, 16-dec). Declared logo-up, the IMU read a pitch of
         * -86 deg and split the heading between yaw and roll. Check on the robot: still, pitch and roll read ~0.
         */
        public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;
        public static final double MOTOR_FREE_RPM = 435.0;   // [supuesto] until Fic confirms the drive reduction

        /** Normal and precision speed scales (Driver 1 sticks). */
        public static final double NORMAL_SPEED = 0.8;
        public static final double PRECISION_SPEED = 0.4;

        private Drivetrain() {}
    }

    /**
     * Three dead-wheel pods on motor encoder ports. Pedro's revhub {@code Encoder} switches its motor to
     * STOP_AND_RESET_ENCODER and then RUN_WITHOUT_ENCODER, so a pod only shares a port with a motor that has no
     * velocity loop of its own (never the shooter leader).
     */
    public static final class Odometry {
        public static final String LEFT_ENCODER_NAME = "lf";       // CH encoder port 0 (Barrera config)
        public static final String RIGHT_ENCODER_NAME = "shooter2"; // EH encoder port 3 (Barrera config; measured 16-dec)
        public static final String STRAFE_ENCODER_NAME = "intake2"; // CH encoder port 3: the 2nd intake motor's port (16-dec), like lf and shooter2

        // Pod geometry, inches, Pedro's robot frame (x forward, y left), origin at the centre of the 4 drive wheels.
        // [inferido] 16-dic: the pods are not in Fic's CAD; placed with goBILDA's official pod STEP (3110-0001-0002)
        // on Fic's 16-dic chassis and Joaquin's photos. Side pods: block screwed by its side face to the front column of
        // Fic's 32 x 32 holes in each Interno2 plate (block 149..192 mm out, wheel at its middle: 170.5 mm). Strafe pod:
        // block on the flat (front) face of the rear U-channel, on the 2 holes Joaquin marked, reaching 43 mm toward
        // the centre: wheel 79.5 mm behind the centre. Pedro's tuner refines them.
        public static final double LEFT_POD_Y_IN = 6.713;
        public static final double RIGHT_POD_Y_IN = -6.713;
        public static final double STRAFE_POD_X_IN = -3.128;
        public static final double POD_WHEEL_DIAMETER_MM = 32.0;   // [inferido] v1's tuned 0.0020 in/tick at 2000 counts
        public static final double POD_COUNTS_PER_REV = 2000.0;    // [supuesto] goBILDA odometry pod
        /** Ideal pods: inches per count, the same for forward, strafe and (Pedro's convention) turn. */
        public static final double POD_INCHES_PER_COUNT = Math.PI * POD_WHEEL_DIAMETER_MM / 25.4 / POD_COUNTS_PER_REV;
        // Directions measured 16-dec with FicOdometryTest (push forward, push left, turn by hand: x, y, h must rise).
        public static final double LEFT_ENCODER_DIRECTION = -1.0;   // Encoder.REVERSE, measured 16-dec: pushing forward and turning by hand
        public static final double RIGHT_ENCODER_DIRECTION = -1.0;  // Encoder.REVERSE, measured 16-dec: pushing forward and turning by hand
        public static final double STRAFE_ENCODER_DIRECTION = 1.0;  // Encoder.FORWARD, measured 16-dec: pushing to the left by hand

        // FicImuLocalizer, from the 16-dec odometry tests on the robot (P2-P5). Every factor below was taken from a robot
        // log replayed through ImuPodOdometry itself, not from Pedro's pose.
        /** True distance / pod distance, forward pods. Measured 16-dec P4 (log 201244): 49.60 and 49.62 in for 50.00 in. */
        public static final double FORWARD_POD_SCALE = 1.0079;
        /**
         * True distance / pod distance, strafe pod. Measured 16-dec P4 (log 201244): 49.93, 49.70, 49.54 and 49.57 in for
         * 50.00 in against the wall, with the IMU's heading in the strafe pod's turn term (Pedro's pose, with the pods'
         * heading there, read 1.15 % short).
         */
        public static final double STRAFE_POD_SCALE = 1.0063;
        /** True turn / IMU turn. Measured 16-dec P3 (logs 194540, 194930): the IMU counts +0.74..+0.78 % on 10 turns each way. */
        public static final double IMU_TURN_SCALE = 0.9925;
        /**
         * IMU yaw drift while the flywheels spin, deg/min, taken out of the heading. Measured 16-dec P2 (log 193001): -1.7
         * deg/min, steady, robot still, flywheels at 2150 RPM for 58 s; gone when they stop. One point only: other speeds
         * [supuesto] the same; re-measure (P2) after changing the flywheel motors.
         */
        public static final double FLYWHEEL_IMU_DRIFT_DEG_PER_MIN = -1.7;
        /** Above this leader speed the flywheels count as spinning [supuesto: half the 2150 RPM where the drift was measured]. */
        public static final double FLYWHEEL_ON_RPM = 1000.0;

        private Odometry() {}
    }

    /**
     * Flywheel: two 6000 rpm motors geared to each other, 24T to 24T belt to the 4" flywheel (1:1).
     * One encoder (the leader's) and one software velocity loop; both motors get the same power.
     */
    @Configurable   // Panels: kS, kV, kP, kI, kD tuned live on the robot (Kanban 4.4); the shooter reads them every loop
    public static final class Shooter {
        public static final String LEADER_NAME = "shooter1";    // EH motor 0, encoder read
        public static final String FOLLOWER_NAME = "shooter2"; // EH motor 1, encoder unused
        public static final DcMotorSimple.Direction LEADER_DIRECTION = DcMotorSimple.Direction.FORWARD;     // [supuesto]
        public static final DcMotorSimple.Direction FOLLOWER_DIRECTION = DcMotorSimple.Direction.FORWARD;   // Tupu checked on the robot, 16-dic (manual test)
        public static final double TICKS_PER_REV = 28.0;           // goBILDA 5203 6000 rpm, encoder at the motor
        public static final double MOTOR_TO_FLYWHEEL = 1.0;        // 24T:24T (Joaquin 2026-12-09)
        public static final double FREE_RPM = 6000.0;
        public static final double NOMINAL_VOLTAGE = 12.0;

        // Software loop: power = (kS + kV * target + kP * error + kI * integral + kD * dError/dt) * 12 V / battery.
        public static double kS = 0.0;           // [supuesto] the catalog free speed already includes the motor's friction; 4.4 tunes it
        // Measured on the robot, 16-dic (Fic Shooter Hold Test, fresh battery): 0.548 power at 12 V holds 1757 rpm, so
        // kV = 0.548 / 1757 = 0.00031 (the catalog's 1/6000 left the wheel 333 rpm short with kI = 0).
        public static double kV = 0.00031;
        public static double kP = 0.0006;        // [supuesto]
        // Measured 16-dic: with kI = 0 the wheel crept from 2100 to 2143 RPM over ~30 s at a fixed power (out of the
        // +-50 tolerance, so the gate would not open). kI removes that drift [supuesto value]; it only integrates within
        // I_ZONE_RPM of the target and its term is capped at I_MAX_POWER, so the spin-up from 0 does not wind it up.
        public static double kI = 0.0003;
        public static double I_ZONE_RPM = 150.0;
        public static double I_MAX_POWER = 0.1;
        public static double kD = 0.0;
        /** Full power while the wheel is more than this under the target (bang-bang recovery after a ball; 17-dec,
         *  robot: with kP 0.0006 the wheel only asked 0.84-0.90 power 250 rpm under the target). 0 = off. */
        public static double BOOST_BELOW_RPM = 80.0;   // two encoder steps (~43 rpm each at this loop) under 2160: noise never trips it [inferido]
        /** Spin-up ramp (Tupu, 19-dec: the main fuse blew; robot logs: both flywheel motors ~9 A each at spin-up while
         *  the chassis drives, ~32 A on both hubs). When the target rises by RAMP_MIN_STEP_RPM or more from below it, the
         *  power may rise at most RAMP_POWER_PER_S until the flywheel first reaches RAMP_DONE_ERROR_RPM of the target;
         *  after that (the dips while firing) the PIDF and the boost act at once, as before. 0 = off. */
        public static double RAMP_POWER_PER_S = 1.5;
        public static double RAMP_MIN_STEP_RPM = 300.0, RAMP_DONE_ERROR_RPM = 150.0;
        public static final double RPM_TOLERANCE = 50.0;          // [inferido] under half the twin's scoring window at 1.0-1.3 m (+-72 to +-108 RPM)

        /*
         * Exit speed: the twin's parameter eta = ball exit speed / wheel surface speed (the robot twin,
         * shooter.efficiency). Exit speed = eta * flywheel RPM * 2 pi / 60 * 0.0508 m (4 in wheel, 1:1).
         * [supuesto] eta = 0.40, plausible 0.30-0.47: 0.5 is the no-slip ceiling of one wheel against a fixed hood
         * (Brettle, FRC 199; Pedersen, FRC 449, 2026) and the wheel's inertia lowers it; teams report 0.20-0.45 of
         * surface speed (Chief Delphi thread 394940); 7759's measured shot table fits 0.395-0.40 in the same sim. NECTAR leaves a little slower than POLLEN at the same RPM.
         *
         * Shot table in the twin (fixed 72.5 deg hood, physics on: drag, real field, gate; 20 seeds with the
         * launch spread per row; spots in front of the raised CELL's mouth, horizontal shooter-to-CELL distance):
         *   eta 0.50: 1.0 m 1991 RPM (+-72, 95 %), 1.1 m 2051 (+-96, 95 %), 1.2 m 2150 (+-108, 85 %), 1.3 m 2215 (+-108, 90 %)
         *   eta 0.40: 1.0 m 2489 RPM (+-84, 95 %), 1.1 m 2569 (+-120, 95 %), 1.2 m 2678 (+-132, 90 %), 1.3 m 2765 (+-144, 85 %)
         * Note: these RPMs are what the twin commanded open loop (power x 6000, no flywheel inertia); the wheel was
         * ~3 % faster when the ball left (battery above 12 V), and this code controls the real speed. Closer than 1.0 m
         * the windows shrink to +-12..60 RPM. Which row applies depends on eta, so the shot RPM is set
         * after the robot's eta is measured (below). Source: the team knowledge base shot table study (2026-12-10).
         *
         * Characterize it on the robot (no special tools):
         *  1. Film the mouth from the side at 240 fps with a tape-measure grid in the frame (phone slow motion).
         *  2. At 3 set points (e.g. 2400, 2800, 3200 RPM) shoot 10 POLLEN and 10 NECTAR each, after the wheel
         *     settles; log the leader encoder: RPM just before the shot, minimum RPM, recovery time.
         *  3. Exit speed = ball travel over the first 3-5 frames after it leaves the hood; exit angle from the same
         *     frames (checks the 72.5 deg hood).
         *  4. eta = exit speed / (RPM before the shot * 2 pi / 60 * 0.0508). Mean per ball type -> the twin's
         *     shooter.efficiency (one per ball if they differ by more than 0.02), then rebuild the shot table.
         *  5. Slip check: an RPM drop per shot smaller than the no-slip prediction (see the team knowledge base) means the ball slips on the wheel or hood; try more compression before trusting a low eta.
         * Sources and protocol: see the team knowledge base.
         */

        private Shooter() {}
    }

    /** Intake and indexer share one 312 rpm motor (48T pulley, both stages out at 15T: 3.2:1). */
    /** Preload AUTO (shoot the preload, then leave). */
    @Configurable   // Panels: PACED_VOLLEYS on/off for the robot A/B (18-dec)
    public static final class Auto {
        /** The 3-TIP AUTOs pace each full volley with AutoShoot's BurstPacer (FicThreeTipAuto.volley()). Robot, 17-dec:
         *  paced 90/45, 116 balls left 84 rpm under the target (sd 17); unpaced, only 7 balls, 174 (sd 113). The twin
         *  cannot show it: its gate releases the balls on a timer, whatever the indexer does. */
        public static boolean PACED_VOLLEYS = true;
        // Twin with the shot measured on the robot (17-dec: hood 70.2, topspin, eta 0.506 from video), this AUTO run
        // whole with this code (spin-up overshoot included), 25 seeds per alliance: of the 200 preload POLLEN, 192 in at
        // 2090, 195 at 2120, 198 at 2150, 192 at 2180 RPM. Lower than the settled-wheel window at this pose (~2160-2260):
        // the burst leaves on the overshoot [twin; the launch spread is supuesto, recalibrate on the robot].
        public static final double PRELOAD_RPM = 2150.0;
        public static final double SPINUP_TIMEOUT_MS = 3000.0;  // shoot anyway if the flywheel is not ready by then
        public static final double SETTLE_MS = 300.0;           // in tolerance, wait this, and check again: not on the way up
        public static final double FEED_MS = 2500.0;            // gate open and indexer running: time for the whole preload
        public static final double PATH_TIMEOUT_MS = 4000.0;    // per path: go on (and still leave) if Pedro does not finish
    }

    public static final class IntakeIndexer {
        public static final String MOTOR_NAME = "intake1";         // CH motor 2 (was "intake"; renamed with intake2, 16-dec, like shooter1/2)
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;   // [supuesto]
        /**
         * Second intake motor (Tupu, 16-dec, to try): CH motor port 3, named "intake2" in the hub config (it was
         * "odoStrafe", a name with no motor). Its encoder port carries the strafe pod (Odometry.STRAFE_ENCODER_NAME).
         * Power only: never change its run mode (Pedro's Encoder sets RUN_WITHOUT_ENCODER for the pod).
         */
        public static final String MOTOR2_NAME = "intake2";
        /** REVERSE, measured 17-dec on the robot (Joaquin and Tupu): it pulls the balls in only with Fic Subsystem
         *  Test's INVERT_INTAKE2 = true over the old FORWARD. Panels can still flip each one in the tests. */
        public static final DcMotorSimple.Direction MOTOR2_DIRECTION = DcMotorSimple.Direction.REVERSE;
        public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;
        public static final double IN_POWER = 1.0;                 // [supuesto]
        public static final double OUT_POWER = -0.6;               // [supuesto] operator unjam
        public static final double FREE_RPM = 312.0;
        public static final double STAGE_RATIO = 48.0 / 15.0;      // 3.2:1 speed-up to roller and indexer

        private IntakeIndexer() {}
    }

    /** Servo gate before the shooter: closed holds the 4 balls, open lets them into the flywheel. */
    @Configurable   // Panels: both positions tuned live on the robot (16-dic: it opened but did not close; shortest stroke)
    public static final class Gate {
        public static final String SERVO_NAME = "gate";            // CH servo 0
        // Not final, so Panels can change them and ServoGateIO reads the new value on the next open/close.
        // goBILDA 2000 25-3 Speed (Joaquin, 16-dic): 0.11 s/60 deg at 4.8 V and 300 deg of travel (catalog). Over
        // 500-2500 us that is 0.15 deg/us, and the hub's default 600-2400 us makes 0..1 270 deg [inferido], so 0.5 is
        // 135 deg of stroke; less stroke opens sooner (Kanban 3.4).
        // Measured on the robot, 16-dic (Fic Gate Test + Panels, Joaquin and Tupu): the servo works reversed, 0.25 lets
        // the POLLEN through and 0.37 holds it (0.40 also holds it). 0.12 of travel is ~32 deg [inferido, 270 deg span].
        // Re-measured 16-dic afternoon (Joaquin, Panels): the horn moved on the spline after the indexer pushed the balls
        // against the closed gate, so the same stroke now sits at 0.27 closed / 0.12 open.
        // Third measurement, 16-dic (Panels): the POLLEN pushes the gate when the indexer stacks them against it, which
        // is what kept moving it; now 0.15 closed / 0.0 open (0.0 is the end of the range: no margin left to open more).
        // Fifth measurement, 17-dec afternoon (Panels, Joaquin and Tupu): 0.3 closed / 0.15 open, after 0.6 / 0.43 the
        // same afternoon (the servo still works reversed: open is the lower position).
        // Sixth measurement, 17-dec ~16:30 (Panels, Joaquin and Tupu): 0.55 closed / 0.37 open.
        // Seventh, 18-dec (Panels, Tupu): closed 0.65, open stays 0.37.
        public static double CLOSED_POSITION = 0.65;
        public static double OPEN_POSITION = 0.37;

        private Gate() {}
    }

    /** Pala (scoop), toggled with LB. */
    @Configurable   // Panels: USE_IN_AUTO, and the stowed/deployed positions tuned live like the gate's (18-dec, Tupu)
    public static final class Scoop {
        public static final String SERVO_NAME = "scoop";           // CH servo 0 (robot config, 18/19-dec logs)
        /** The 3-TIP AUTOs lower the pala at each FLOWER pull (FicThreeTipAuto.pull()): down at the pre point
         *  (FlowerPickup.DEPLOY_S), squared, a soft closed-loop drive in to the contact (CONTACT_POWER, AUTO_*), then
         *  the FlowerScoopManeuver legs from the contact on (push, unjam, back out, stow, collect, tail): the same
         *  FlowerPickup values as the pala test and the TeleOp, so tuning them in Panels tunes the AUTO too. Each pull
         *  then takes FicThreeTipAuto.pullSeconds() (~7 s with the defaults, against 3.9 s without the pala). Off until
         *  the pala pulls the POLLEN on the robot (Kanban 3.3, 18-dec). */
        public static boolean USE_IN_AUTO = false;
        // Pala A (short arm, pivot on the intake axle): stowed at 100 deg, down at -23.2 deg (CAD),
        // a 123.2 deg stroke through a 40T:40T gear (1:1). With a 270 deg servo range [inferido] that is
        // 123.2 / 270 = 0.456 of the position range. Position 0 = stowed is set by the gear's phase at assembly;
        // the turning direction is a [supuesto]: flip both values if the pala goes the wrong way.
        // Not final, so Panels can change them; ServoScoopIO reads the new value on the next deploy/stow.
        // Measured on the robot, 18-dec (Panels, Tupu): 0.33 stowed / 0.73 down (stowed was 0.31 earlier the same
        // day), after 0.0 / 0.456 [calculo]. The 0.40 of travel is ~108 deg [inferido, 270 deg span] against the
        // CAD's 123.2 deg.
        // Re-measured 19-dec (Panels, Tupu) after the pala servo was worked on: 0.175 stowed / 0.565 down.
        public static double STOWED_POSITION = 0.175;
        public static double DEPLOYED_POSITION = 0.565;

        // Pala B (high pivot, two servos, one per side on the frame's inner plates, splines on the pivot): stowed
        // at 120 deg, down at -53.7 deg (CAD), a 173.7 deg stroke driven directly: 173.7 / 270 = 0.643. Only built in
        // dual mode (chosen at init of the pala test); the right servo faces the left one, so it runs REVERSE.
        public static final String RIGHT_SERVO_NAME = "scoopRight"; // CH servo 2, pala B only
        public static double DUAL_STOWED_POSITION = 0.5;      // Panels, 19-dec (Tupu)
        public static double DUAL_DEPLOYED_POSITION = 0.643;  // [calculo]

        private Scoop() {}
    }

    /**
     * The pala pickup at a FLOWER (commands/fic/FlowerScoopManeuver), timed and open loop: down, a fast approach, a
     * slower contact leg, push, optional unjam, back out, up, optional collect, tail. Used by FicScoopFlowerTest and
     * by the TeleOp (driver A held). Every value is live in Panels; the leg times follow from the powers through
     * {@link #MPS_PER_POWER}, so lowering a power does not stop the robot short of the FLOWER.
     */
    @Configurable   // Panels: tune the pickup on the robot with FicScoopFlowerTest (18-dec)
    public static final class FlowerPickup {
        /** Front to the FLOWER's lower ring at the start (from a match video: ~0.35 m). */
        public static double START_GAP_M = 0.35;
        /** Drive power of the approach leg (the test's dpad up/down changes it in init). */
        public static double APPROACH_POWER = 0.30;
        /**
         * The last this-many metres before the bar touches the ring are driven at {@link #CONTACT_POWER} (~0.25 m/s
         * against 0.45), so the pala does not hit the FLOWER at the approach speed (Joaquin, 18-dec). 0 = one leg at
         * the approach power (the 15-dec maneuver). Twin only, and with another maneuver (constant speed, then a full-power push): pala
         * v9, seeds 20-69, all 4 in with a wheel touch in 27/50 at 0.60 m/s, 29 at 0.45, 25 at 0.35, 31 at 0.25, so the
         * contact speed did not change the pickup within the noise there [inferido; not on the robot].
         */
        public static double CONTACT_ZONE_M = 0.08;
        public static double CONTACT_POWER = 0.18;
        /** The bar touches the FLOWER this far before the front does: its leading edge, down, past the front plates
         *  (v9 as printed 0.134 m, pala B 0.086 m) [CAD]. The contact leg starts CONTACT_ZONE_M before that touch. */
        public static double PALA_REACH_M = 0.134;
        public static double DUAL_PALA_REACH_M = 0.086;
        /**
         * Open-loop speed per unit power past the deadband: v = MPS_PER_POWER * (power - DEADBAND_POWER). Twin, open
         * field: 0.25 -> 0.35 m/s, 0.35 -> 0.51, 0.45 -> 0.67 (fit: zero at 0.03); scaled so that 0.30 gives 0.45 m/s,
         * the speed of the match video [calculo, twin]. On the robot, check the speed on video and adjust this.
         */
        public static double MPS_PER_POWER = 1.67;
        public static double DEADBAND_POWER = 0.03;
        /** Keep the contact power this long past the nominal arrival, so the contact happens under power [supuesto]. */
        public static double APPROACH_EXTRA_S = 0.4;
        /** Pala A down: 123.2 deg at 0.25 s/60 deg = 0.51 s, plus margin [supuesto]. Also the stow wait. */
        public static double DEPLOY_S = 0.6;
        /** Pala B: 173.7 deg at 0.25 s/60 deg = 0.72 s, plus margin [supuesto]. */
        public static double DEPLOY_DUAL_S = 0.8;
        /** Keep pushing against the FLOWER after the soft contact. Full power, 1.2 s, as the calibrated FLOWER twin's
         *  maneuver (pala v9: push 1.0 for 1.2 s); in the full-match twin with the pala's physics the AUTO then gets
         *  the 4 POLLEN in 37/38 FLOWERs (0.6: 32/38, 0.3: 32/38; the old 0.10 for 0.8 s with 2 unjams: 17/19 but too
         *  slow for the far FLOWER) [inferido, twin]. The
         *  contact itself stays soft (CONTACT_POWER). */
        public static double PUSH_S = 1.2;
        public static double PUSH_POWER = 1.0;
        /** Unjam: back off this far and drive in again, this many times [supuesto]. */
        public static boolean UNJAM = true;
        public static double UNJAM_BACK_M = 0.05;
        public static int UNJAM_TIMES = 1;     // one back-and-in: 2 cost the far FLOWER in the AUTO (twin)
        /**
         * Back out this far before raising the pala. Down, the bar reaches ~0.16 m past the front and slides into the
         * FLOWER's Retrieval Opening; raised there, it hooks the underside of the middle ring (97 mm up) and the servo
         * stalls (seen in the twin with both palas). The robot stops ~0.10 m short of the ring, so back out 0.20 m to
         * take the bar's leading edge past the ring's outer edge, with margin [calculo, twin].
         */
        public static double STOW_BACK_M = 0.20;
        /** Pala B: its high pivot swings the bar ~0.08 m forward on the way up and its shorter bar lets the robot get
         *  ~0.08 m closer: back out 0.30 m [calculo, twin]. */
        public static double STOW_BACK_DUAL_M = 0.30;
        /** Power of the back-out and of the collect leg. */
        public static double BACK_POWER = 0.30;
        /** Collect: after raising the pala, drive back in with the intake this much past the back-out [supuesto]. */
        public static boolean COLLECT = false; // the twin got as many with it off (37/38) and 1.5 s faster
        public static double COLLECT_EXTRA_S = 0.3;
        /** Keep the intake running after the pala goes up, for the last POLLEN in the mouth [supuesto]. */
        /** Hold still after the pushes, pala down, intake in, so the POLLEN the pala pulled get swallowed (Tupu, 19-dec,
         *  robot: the pala pulls them but the intake had no time) [supuesto: 1.0 s, tune in Panels]. 0 = off. */
        public static double INTAKE_HOLD_S = 1.0;
        public static double TAIL_S = 0.0;     // the AUTO's next leg keeps nothing in the mouth: 0 (twin)

        // ---- AUTO (FicThreeTipAuto.pull()): from the pre point 8 in before the FLOWER, all at CONTACT_POWER, then ----
        // ---- PUSH_POWER until the pull time ends. APPROACH_POWER is not used there: the pre point is already close. ----
        /** Before driving in: hold the pre point until the heading is within this of the FLOWER's (intake parallel to the
         *  frame, head-on), at most AUTO_SQUARE_MAX_S [supuesto]. */
        public static double AUTO_SQUARE_DEG = 2.0;
        public static double AUTO_SQUARE_MAX_S = 0.5;
        /** Side correction on the way in, power per inch off the FLOWER's line, capped [supuesto]. Off once pressing. */
        public static double AUTO_SIDE_KP = 0.05;
        public static double AUTO_SIDE_MAX = 0.15;

        private FlowerPickup() {}
    }

    /**
     * Limelight 3A on a printed bracket on Fic's goBILDA beam (1121 + 1143) between the Main plates, holes A1/A2.
     * Study and mount: see the team knowledge base.
     */
    public static final class Limelight {
        public static final String NAME = "limelight";
        public static final int APRILTAG_PIPELINE = 0;             // [supuesto] slot set up in the web UI
        public static final int POLL_RATE_HZ = 100;                // SDK 12 default and the official FTC example
        public static final long MAX_STALENESS_MS = 100L;          // official FTC example (docs.limelightvision.io)
        public static final double TAG_SIZE_MM = 82.55;            // manual 9.9: 3.25 in; the 3A ships set to 101.6

        /*
         * Camera pose in the robot frame: x forward (the intake end), y left, z up, origin at the footprint centre on
         * the floor; pitch positive up, yaw CCW from forward. The lens, not the body centre. The mount notes in the team
         * knowledge base say which sign each web UI field takes. [pendiente: estudio dinámico] mount pose used: lens at viewer x -85, y 0, z 265 mm,
         * pitch 40, yaw -10 (toward the robot's left; the flywheel itself is centred). Regenerate with the mount CAD script
         * in harmony and keep these in step with the printed bracket.
         */
        public static final double CAMERA_FORWARD_M = 0.0916;
        public static final double CAMERA_LEFT_M = 0.0;
        public static final double CAMERA_UP_M = 0.265;
        public static final double CAMERA_PITCH_DEG = 40.0;
        public static final double CAMERA_YAW_DEG = 170.0;
        /** Roll of the image about the optical axis: 0 or 180 (Limelight3AIO negates tx and ty at 180). The Limelight is
         *  mounted upside down (Joaquin, 17-dec; the 17-dec field logs fit a 180 deg roll at 0.5 deg rms, 9.7 near 0).
         *  Keep it in step with the twin's camera roll. */
        public static final double CAMERA_ROLL_DEG = 180.0;

        private Limelight() {}
    }

    private FicBotConstants() {}
}
