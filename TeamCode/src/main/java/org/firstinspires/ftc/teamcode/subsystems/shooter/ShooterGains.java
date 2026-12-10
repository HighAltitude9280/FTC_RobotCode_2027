package org.firstinspires.ftc.teamcode.subsystems.shooter;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.constants.LowAltitudeConstants;

/**
 * Velocity gains and tolerance the {@link Shooter} pushes to its IO every loop. Read each call, so values tuned live
 * (Panels) take effect without rebuilding the subsystem.
 */
public interface ShooterGains {
    double kP();

    double kI();

    double kD();

    /** Feedforward: kF for the v1 motor loop, kV (power per flywheel RPM) for the Fic Bot's software loop. */
    double kF();

    double rpmTolerance();

    /** The v1 robot, {@link LowAltitudeConstants.Shooter}. */
    ShooterGains V1 = new ShooterGains() {
        @Override public double kP() { return LowAltitudeConstants.Shooter.kP; }
        @Override public double kI() { return LowAltitudeConstants.Shooter.kI; }
        @Override public double kD() { return LowAltitudeConstants.Shooter.kD; }
        @Override public double kF() { return LowAltitudeConstants.Shooter.kF; }
        @Override public double rpmTolerance() { return LowAltitudeConstants.Shooter.RPM_TOLERANCE; }
    };

    /** The Fic Bot, {@link FicBotConstants.Shooter}. */
    ShooterGains FIC_BOT = new ShooterGains() {
        @Override public double kP() { return FicBotConstants.Shooter.kP; }
        @Override public double kI() { return FicBotConstants.Shooter.kI; }
        @Override public double kD() { return FicBotConstants.Shooter.kD; }
        @Override public double kF() { return FicBotConstants.Shooter.kV; }
        @Override public double rpmTolerance() { return FicBotConstants.Shooter.RPM_TOLERANCE; }
    };
}
