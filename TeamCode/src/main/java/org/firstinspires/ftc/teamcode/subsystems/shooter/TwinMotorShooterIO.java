package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Fic Bot flywheel: two motors geared together, read through the leader's encoder only, driven by one software
 * velocity loop that sends the same power to both. Two built-in velocity loops would fight each other through the
 * gears, so neither motor runs RUN_USING_ENCODER.
 *
 * <p>The loop runs in {@link #updateInputs}, which the subsystem calls once per loop. Gains are in power units:
 * {@code setVelocityPIDF(p, i, d, f)} maps f to kV (power per flywheel RPM). Battery sag is compensated by
 * scaling with 12 V / measured voltage.
 */
public class TwinMotorShooterIO implements ShooterIO {
    private final DcMotorEx leader;
    private final DcMotorEx follower;
    private final VoltageSensor battery;

    private double targetRPM = 0.0;
    private double kP = FicBotConstants.Shooter.kP;
    private double kI = FicBotConstants.Shooter.kI;
    private double kD = FicBotConstants.Shooter.kD;
    private double kV = FicBotConstants.Shooter.kV;
    private double integral = 0.0;
    private double lastError = 0.0;
    private long lastNanos = 0L;
    private double lastPower = 0.0;
    private double lastVolts = 0.0;
    private boolean ramping = false;

    public TwinMotorShooterIO(HardwareMap hardwareMap, String leaderName, String followerName) {
        leader = hardwareMap.get(DcMotorEx.class, leaderName);
        follower = hardwareMap.get(DcMotorEx.class, followerName);
        battery = hardwareMap.voltageSensor.iterator().next();

        leader.setDirection(FicBotConstants.Shooter.LEADER_DIRECTION);
        follower.setDirection(FicBotConstants.Shooter.FOLLOWER_DIRECTION);
        for (DcMotorEx m : new DcMotorEx[] {leader, follower}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // a flywheel coasts down
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Flywheel RPM from the leader's encoder. */
    private double readRPM() {
        double ticksPerSecond = leader.getVelocity();
        return ticksPerSecond / FicBotConstants.Shooter.TICKS_PER_REV * 60.0
                / FicBotConstants.Shooter.MOTOR_TO_FLYWHEEL;
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        double rpm = readRPM();
        inputs.currentRPM = rpm;

        long now = System.nanoTime();
        double dt = lastNanos == 0L ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;

        if (targetRPM <= 0.0) {
            integral = 0.0;
            lastError = 0.0;
            apply(0.0);
            return;
        }
        double error = targetRPM - rpm;
        if (dt > 0.0 && Math.abs(error) < FicBotConstants.Shooter.I_ZONE_RPM) integral += error * dt;
        if (kI > 0.0) {                                  // anti-windup: the I term never exceeds I_MAX_POWER
            double cap = FicBotConstants.Shooter.I_MAX_POWER / kI;
            integral = Math.max(-cap, Math.min(cap, integral));
        }
        double derivative = dt > 0.0 ? (error - lastError) / dt : 0.0;
        lastError = error;

        double power = FicBotConstants.Shooter.kS + kV * targetRPM + kP * error + kI * integral + kD * derivative;
        double volts = battery.getVoltage();
        lastVolts = volts;
        if (volts > 1.0) power *= FicBotConstants.Shooter.NOMINAL_VOLTAGE / volts;
        if (FicBotConstants.Shooter.BOOST_BELOW_RPM > 0.0 && error > FicBotConstants.Shooter.BOOST_BELOW_RPM) power = 1.0;
        power = Math.max(0.0, Math.min(1.0, power));   // never drives the flywheel backwards
        if (error <= FicBotConstants.Shooter.RAMP_DONE_ERROR_RPM) ramping = false;
        if (ramping && FicBotConstants.Shooter.RAMP_POWER_PER_S > 0.0)
            power = Math.min(power, lastPower + FicBotConstants.Shooter.RAMP_POWER_PER_S * Math.min(dt, 0.1));
        apply(power);
    }

    private void apply(double power) {
        if (power != lastPower) {
            leader.setPower(power);
            follower.setPower(power);
            lastPower = power;
        }
    }

    @Override
    public void setTargetRPM(double targetRPM) {
        // A cold start (a big rise of the target): ramp the power (FicBotConstants.Shooter.RAMP_*).
        if (targetRPM - this.targetRPM >= FicBotConstants.Shooter.RAMP_MIN_STEP_RPM) ramping = true;
        this.targetRPM = targetRPM;
    }

    @Override
    public void setVelocityPIDF(double p, double i, double d, double f) {
        kP = p;
        kI = i;
        kD = d;
        kV = f;
    }

    /** Last power sent to both motors (telemetry). */
    public double getAppliedPower() {
        return lastPower;
    }

    /** Battery voltage read by the last loop that ran the flywheel (0 before the first one); for the run log. */
    public double getBatteryVolts() {
        return lastVolts;
    }

    /** Raw count of the leader's encoder (28 per motor turn); for the run log, which times the burst from it. */
    public int getLeaderPosition() {
        return leader.getCurrentPosition();
    }
}
