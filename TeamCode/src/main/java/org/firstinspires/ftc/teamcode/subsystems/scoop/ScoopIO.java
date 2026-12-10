package org.firstinspires.ftc.teamcode.subsystems.scoop;

/** Pala (scoop) servo, toggled by Driver 1 with LB. */
public interface ScoopIO {
    void setDeployed(boolean deployed);

    boolean isDeployed();
}
