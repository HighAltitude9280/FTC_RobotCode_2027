package org.firstinspires.ftc.teamcode.subsystems.scoop;

/** Pala (scoop), toggled by Driver 1 with LB. Starts stowed. */
public class Scoop {
    private final ScoopIO io;

    public Scoop(ScoopIO io) {
        this.io = io;
    }

    public void deploy() {
        io.setDeployed(true);
    }

    public void stow() {
        io.setDeployed(false);
    }

    public void toggle() {
        io.setDeployed(!io.isDeployed());
    }

    /** The commanded state; the servo takes a moment to get there. */
    public boolean isDeployed() {
        return io.isDeployed();
    }

    /** The last position sent to the servo(s) (0..1), not a measured one. */
    public double getPosition() {
        return io.getPosition();
    }
}
