package org.firstinspires.ftc.teamcode.subsystems.intake;

public interface IntakeIO {
    void setIntakeMotorPower(double intakePower);

    /** Flip each motor against its configured direction (test OpModes, Panels). No-op for IOs without it. */
    default void setInverted(boolean motor1, boolean motor2) {}

    default void stop() {
        setIntakeMotorPower(0.0);
    }
}
