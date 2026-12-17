package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants.Odometry;

/**
 * The Fic's localizer: x and y from the three dead-wheel pods, heading from the Control Hub IMU, all through
 * {@link ImuPodOdometry} (the math a robot log can be replayed through on a PC).
 * Why not Pedro's {@code ThreeWheelIMULocalizer}: it falls back to the pods' heading whenever the IMU moved less than
 * 5e-5 rad in a loop, which is exactly while strafing straight, where the pods' heading fails.
 * The IMU's yaw is read as a change per loop, so an IMU resetYaw() would read as a turn: call {@link #reset()} (or
 * {@link #rebaseYaw()}) right after it. Nothing that uses this localizer (the autos) resets the yaw after init.
 */
public class FicImuLocalizer implements Localizer {
    private final Encoder left, right, strafe;
    private final IMU imu;
    private final DcMotorEx flywheel;   // the shooter leader, read only to know whether the flywheels spin
    private final ImuPodOdometry odo;
    private final Timer timer = new Timer();
    private MotionState motionState = MotionState.zero();
    private boolean flywheelsOn;

    public FicImuLocalizer(HardwareMap h) {
        left = encoder(h, Odometry.LEFT_ENCODER_NAME, Odometry.LEFT_ENCODER_DIRECTION);
        right = encoder(h, Odometry.RIGHT_ENCODER_NAME, Odometry.RIGHT_ENCODER_DIRECTION);
        strafe = encoder(h, Odometry.STRAFE_ENCODER_NAME, Odometry.STRAFE_ENCODER_DIRECTION);
        imu = h.get(IMU.class, FicBotConstants.Drivetrain.IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(FicBotConstants.Drivetrain.IMU_LOGO,
                FicBotConstants.Drivetrain.IMU_USB)));
        flywheel = h.get(DcMotorEx.class, FicBotConstants.Shooter.LEADER_NAME);
        odo = new ImuPodOdometry(Odometry.LEFT_POD_Y_IN, Odometry.RIGHT_POD_Y_IN, Odometry.STRAFE_POD_X_IN,
                Odometry.POD_INCHES_PER_COUNT * Odometry.FORWARD_POD_SCALE,
                Odometry.POD_INCHES_PER_COUNT * Odometry.STRAFE_POD_SCALE,
                Odometry.IMU_TURN_SCALE, Math.toRadians(Odometry.FLYWHEEL_IMU_DRIFT_DEG_PER_MIN) / 60.0);
        odo.update(0, 0, 0, yaw(), false, 0);   // first yaw: later loops use only its change
        timer.reset();
    }

    private static Encoder encoder(HardwareMap h, String name, double direction) {
        Encoder e = new Encoder(h.get(DcMotorEx.class, name));
        e.setDirection(direction);
        return e;
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        double dt = timer.nanoseconds() / 1e9;
        timer.reset();
        left.update(); right.update(); strafe.update();
        flywheelsOn = Math.abs(flywheel.getVelocity()) / FicBotConstants.Shooter.TICKS_PER_REV * 60.0
                > Odometry.FLYWHEEL_ON_RPM;
        odo.update(left.getDeltaPosition(), right.getDeltaPosition(), strafe.getDeltaPosition(), yaw(), flywheelsOn, dt);
        motionState = MotionState.ofVelocity(pose(), new Velocity(odo.vx(), odo.vy(), odo.omega()));
    }

    @Override
    public Pose pose() {
        return new Pose(odo.x(), odo.y(), odo.heading());
    }

    @Override
    public void setPose(Pose p) {
        odo.setPose(p.x(), p.y(), p.heading());
        motionState = motionState.withPose(pose());
    }

    @Override
    public MotionState state() {
        return motionState;
    }

    /** Pose (0, 0, 0), and the IMU's yaw now as the reference (so a resetYaw() just before does not read as a turn). */
    @Override
    public void reset() {
        rebaseYaw();
        setPose(new Pose(0, 0, 0));
    }

    /** The IMU's yaw now becomes the reference, with no turn: call it right after the IMU's resetYaw(). */
    public void rebaseYaw() {
        odo.rebaseYaw(yaw());
    }

    /** Whether the last update took the flywheels' IMU drift out. */
    public boolean flywheelsOn() {
        return flywheelsOn;
    }
}
