package org.firstinspires.ftc.teamcode.subsystems.limelight;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Where the Limelight sits on the robot, and the geometry that turns a Limelight angle (tx, ty) into a direction or a
 * point in the robot frame. Pure math: no hardware, so it runs in the simulator and in unit checks.
 *
 * <p>Robot frame: x forward (the intake end, as in the robot twin), y left, z up, origin at the
 * footprint centre on the floor. Angles: pitch positive up, yaw positive counter-clockwise seen from above, 0 = forward.
 * The values come from the mount CAD (see the team knowledge base), not from the web UI.
 *
 * <p>The camera looks over the shooter (yaw near 180) and is turned toward the flywheel side, so tx = 0 does not mean
 * the shooter points at the target: use {@link #pointAtHeight} and {@link #bearingFrom} to aim from the release point.
 * tx and ty must be measured from the image centre (keep the pipeline crosshair at 0, 0).
 */
public final class LimelightMount {
    public final double forwardM;
    public final double leftM;
    public final double upM;
    public final double pitchDeg;
    public final double yawDeg;

    public LimelightMount(double forwardM, double leftM, double upM, double pitchDeg, double yawDeg) {
        this.forwardM = forwardM;
        this.leftM = leftM;
        this.upM = upM;
        this.pitchDeg = pitchDeg;
        this.yawDeg = yawDeg;
    }

    /** The Fic Bot mount, from {@link FicBotConstants.Limelight}. */
    public static LimelightMount ficBot() {
        return new LimelightMount(FicBotConstants.Limelight.CAMERA_FORWARD_M, FicBotConstants.Limelight.CAMERA_LEFT_M,
                FicBotConstants.Limelight.CAMERA_UP_M, FicBotConstants.Limelight.CAMERA_PITCH_DEG,
                FicBotConstants.Limelight.CAMERA_YAW_DEG);
    }

    /**
     * Unit direction {x, y, z} in the robot frame of a target seen at (tx, ty). Limelight: tx positive to the right of
     * the image, ty positive up; pinhole model, so the camera-frame ray is (1, -tan tx, tan ty).
     */
    public double[] directionRobot(double txDeg, double tyDeg) {
        double cx = 1.0, cy = -Math.tan(Math.toRadians(txDeg)), cz = Math.tan(Math.toRadians(tyDeg));
        double th = Math.toRadians(pitchDeg), ps = Math.toRadians(yawDeg);
        double x1 = cx * Math.cos(th) - cz * Math.sin(th);     // pitch: the optical axis tilts from +x toward +z
        double z1 = cx * Math.sin(th) + cz * Math.cos(th);
        double x = x1 * Math.cos(ps) - cy * Math.sin(ps);       // yaw about +z
        double y = x1 * Math.sin(ps) + cy * Math.cos(ps);
        double n = Math.sqrt(x * x + y * y + z1 * z1);
        return new double[] {x / n, y / n, z1 / n};
    }

    /** Bearing of the target as seen from the camera, degrees CCW from robot forward, in (-180, 180]. */
    public double bearingFromCameraDeg(double txDeg, double tyDeg) {
        double[] d = directionRobot(txDeg, tyDeg);
        return Math.toDegrees(Math.atan2(d[1], d[0]));
    }

    /**
     * Robot-frame point {x, y, z} (m) where the ray to the target crosses the horizontal plane z = heightM (e.g. the
     * height of a CELL's tags for the current HIVE state). Null if the ray never reaches that height.
     */
    public double[] pointAtHeight(double txDeg, double tyDeg, double heightM) {
        double[] d = directionRobot(txDeg, tyDeg);
        if (Math.abs(d[2]) < 1e-6) return null;
        double t = (heightM - upM) / d[2];
        if (t <= 0) return null;
        return new double[] {forwardM + t * d[0], leftM + t * d[1], heightM};
    }

    /** Bearing (degrees CCW from robot forward) of a robot-frame point seen from another robot-frame point (x, y). */
    public static double bearingFrom(double[] point, double fromForwardM, double fromLeftM) {
        return Math.toDegrees(Math.atan2(point[1] - fromLeftM, point[0] - fromForwardM));
    }

    /**
     * Pedro heading (degrees, CCW, 0 = Pedro +x) to the FTC field yaw that {@code updateRobotOrientation} expects:
     * heading + 90, wrapped to [-180, 180). [inferido] Pedro 2's FTCCoordinates and DECODE teams 18996 and 24064
     * (see the team knowledge base); check it on the field for BIOBUZZ before MegaTag2 is used.
     */
    public static double pedroToFtcYawDeg(double pedroHeadingDeg) {
        double y = pedroHeadingDeg + 90.0;
        return y - 360.0 * Math.floor((y + 180.0) / 360.0);
    }
}
