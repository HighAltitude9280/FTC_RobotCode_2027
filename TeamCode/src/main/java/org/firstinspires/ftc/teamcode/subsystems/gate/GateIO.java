package org.firstinspires.ftc.teamcode.subsystems.gate;

/** Servo gate in front of the shooter: closed holds the balls, open feeds them into the flywheel. */
public interface GateIO {
    void setOpen(boolean open);

    boolean isOpen();
}
