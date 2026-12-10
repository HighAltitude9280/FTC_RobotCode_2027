package org.firstinspires.ftc.teamcode.subsystems.gate;

/** Gate in front of the shooter: closed holds the balls, open feeds them into the flywheel. Starts closed. */
public class Gate {
    private final GateIO io;

    public Gate(GateIO io) {
        this.io = io;
    }

    public void open() {
        io.setOpen(true);
    }

    public void close() {
        io.setOpen(false);
    }

    public void toggle() {
        io.setOpen(!io.isOpen());
    }

    /** The commanded state; the servo takes a moment to get there. */
    public boolean isOpen() {
        return io.isOpen();
    }
}
