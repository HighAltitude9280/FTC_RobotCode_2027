package org.firstinspires.ftc.teamcode.pedro;

/**
 * Pose math of {@link FicImuLocalizer}, free of the FTC SDK so a robot log can be replayed through the same code on a
 * PC. Translation comes from the three dead-wheel pods, with
 * Pedro's three-wheel formulas; heading comes from the IMU, times a scale and minus the drift the flywheels put on it.
 * The pods' own heading (left minus right) is never used: sideways, the two forward pods read different distances and
 * turned 3-6 degrees per 50 in of strafe (16-dec test P4, log 201244), and over a 2:30 drive they ended 33-80 degrees off
 * (P5, log 203727) while the corrected IMU ended 1-2 degrees off.
 * Units: inches, radians, seconds; field frame as Pedro's (x forward at heading 0, heading counterclockwise).
 */
public final class ImuPodOdometry {
    private final double leftPodY, rightPodY, strafePodX, forwardInPerTick, strafeInPerTick, imuScale, flywheelDriftRadPerS;
    private double x, y, heading, lastYaw, vx, vy, omega;
    private boolean haveYaw;

    /**
     * @param leftPodY, rightPodY  lateral offset of each forward pod from the turning centre (in, left positive)
     * @param strafePodX           forward offset of the strafe pod (in)
     * @param forwardInPerTick     inches per count of the forward pods
     * @param strafeInPerTick      inches per count of the strafe pod
     * @param imuScale             true turn / IMU turn
     * @param flywheelDriftRadPerS how fast the IMU's yaw drifts while the flywheels run (rad/s, taken out)
     */
    public ImuPodOdometry(double leftPodY, double rightPodY, double strafePodX, double forwardInPerTick,
                          double strafeInPerTick, double imuScale, double flywheelDriftRadPerS) {
        this.leftPodY = leftPodY; this.rightPodY = rightPodY; this.strafePodX = strafePodX;
        this.forwardInPerTick = forwardInPerTick; this.strafeInPerTick = strafeInPerTick;
        this.imuScale = imuScale; this.flywheelDriftRadPerS = flywheelDriftRadPerS;
    }

    public void setPose(double x, double y, double heading) {
        this.x = x; this.y = y; this.heading = heading;
    }

    /** Takes imuYaw as the new reference without turning: call it right after the IMU's yaw was reset. */
    public void rebaseYaw(double imuYaw) {
        lastYaw = imuYaw; haveYaw = true;
    }

    /**
     * One loop.
     * @param dLeft, dRight, dStrafe pod count changes since the last call, with the encoder directions applied
     * @param imuYaw      the IMU's yaw now (rad, any wrap); only its change since the last call is used
     * @param flywheelsOn whether the flywheels spin (their drift is taken out)
     * @param dt          seconds since the last call
     */
    public void update(double dLeft, double dRight, double dStrafe, double imuYaw, boolean flywheelsOn, double dt) {
        double dYaw = haveYaw ? wrap(imuYaw - lastYaw) : 0.0;
        lastYaw = imuYaw; haveYaw = true;
        double dTheta = dYaw * imuScale - (flywheelsOn ? flywheelDriftRadPerS * dt : 0.0);
        double forward = forwardInPerTick * (dRight * leftPodY - dLeft * rightPodY) / (leftPodY - rightPodY);
        double strafe = strafeInPerTick * dStrafe - strafePodX * dTheta;   // the strafe pod also rolls when the robot turns
        double a, b;                                                       // constant-curvature step, as Pedro's
        if (Math.abs(dTheta) < 1e-3) { a = 1 - dTheta * dTheta / 6; b = dTheta / 2; }
        else { a = Math.sin(dTheta) / dTheta; b = (1 - Math.cos(dTheta)) / dTheta; }
        double lx = a * forward - b * strafe, ly = b * forward + a * strafe;
        double c = Math.cos(heading), s = Math.sin(heading);
        double gx = c * lx - s * ly, gy = s * lx + c * ly;
        x += gx; y += gy; heading += dTheta;
        if (dt > 0) { vx = gx / dt; vy = gy / dt; omega = dTheta / dt; }
    }

    public double x() { return x; }
    public double y() { return y; }
    public double heading() { return heading; }
    /** Field-frame velocity of the last step (in/s, in/s, rad/s). */
    public double vx() { return vx; }
    public double vy() { return vy; }
    public double omega() { return omega; }

    static double wrap(double r) {
        while (r > Math.PI) r -= 2 * Math.PI;
        while (r < -Math.PI) r += 2 * Math.PI;
        return r;
    }
}
