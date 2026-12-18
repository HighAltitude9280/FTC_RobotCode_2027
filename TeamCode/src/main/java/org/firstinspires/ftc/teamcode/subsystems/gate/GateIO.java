package org.firstinspires.ftc.teamcode.subsystems.gate;

/** Servo gate in front of the shooter: closed holds the balls, open feeds them into the flywheel. */
public interface GateIO {
    void setOpen(boolean open);

    boolean isOpen();

    /** The last position sent to the servo (0..1); the servo takes a moment to get there. */
    double getPosition();
}
