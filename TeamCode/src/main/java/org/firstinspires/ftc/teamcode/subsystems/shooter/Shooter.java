package org.firstinspires.ftc.teamcode.subsystems.shooter;

public class Shooter {
    private final ShooterIO io;
    private final ShooterGains gains;
    private final ShooterIOInputs inputs = new ShooterIOInputs();

    private double targetRPM = 0.0;

    /** The v1 robot's gains. */
    public Shooter(ShooterIO io) {
        this(io, ShooterGains.V1);
    }

    public Shooter(ShooterIO io, ShooterGains gains) {
        this.io = io;
        this.gains = gains;
    }

    public void setTargetRPM(double targetRPM) {
        this.targetRPM = targetRPM;
        io.setTargetRPM(targetRPM);
    }

    public void stop() {
        targetRPM = 0.0;
        io.stop();
    }

    public void periodic() {
        io.setVelocityPIDF(gains.kP(), gains.kI(), gains.kD(), gains.kF());

        io.updateInputs(inputs);
    }

    public boolean isAtTargetRPM() {
        return Math.abs(inputs.currentRPM - targetRPM)
                <= gains.rpmTolerance();
    }

    public double getCurrentRPM() {
        return inputs.currentRPM;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getRPMError() {
        return targetRPM - inputs.currentRPM;
    }
}
