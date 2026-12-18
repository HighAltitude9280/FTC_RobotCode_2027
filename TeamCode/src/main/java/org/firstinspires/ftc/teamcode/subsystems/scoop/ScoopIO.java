package org.firstinspires.ftc.teamcode.subsystems.scoop;

/** Pala (scoop) servo, toggled by Driver 1 with LB. */
public interface ScoopIO {
    void setDeployed(boolean deployed);

    boolean isDeployed();

    /** The last position sent to the servo(s) (0..1); the servo takes a moment to get there. */
    double getPosition();
}
