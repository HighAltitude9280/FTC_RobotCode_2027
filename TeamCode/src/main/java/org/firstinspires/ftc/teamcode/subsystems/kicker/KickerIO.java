package org.firstinspires.ftc.teamcode.subsystems.kicker;

public interface KickerIO {
    void setKickerServoPower(double kickerPower);

    default void stop() {setKickerServoPower(0);}
}
