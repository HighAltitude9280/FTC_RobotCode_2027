package org.firstinspires.ftc.teamcode.subsystems.feeder;

public interface FeederIO {
    void setFeederMotorPower(double feederPower);

    default void stop() {
        setFeederMotorPower(0.0);
    }
}
