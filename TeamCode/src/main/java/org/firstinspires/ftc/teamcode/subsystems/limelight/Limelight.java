package org.firstinspires.ftc.teamcode.subsystems.limelight;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Limelight 3A: reads one result per loop and answers which tags it sees and where. Aiming math (tx, ty to the robot
 * frame) lives in {@link LimelightMount}. The MegaTag2 pose stays telemetry only (see {@link LimelightIO}), so this
 * class never sends the robot yaw: on the real camera that is a blocking HTTP POST.
 */
public class Limelight {
    private final LimelightIO io;
    private final LimelightIOInputs inputs = new LimelightIOInputs();
    private double lastFrameMs = Double.NaN;
    private boolean newFrame = false;

    public Limelight(LimelightIO io) {
        this.io = io;
    }

    public void start() {
        io.start();
    }

    public void stop() {
        io.stop();
    }

    public void setPipeline(int index) {
        io.setPipeline(index);
    }

    /** Call once per loop, before reading anything else. */
    public void periodic() {
        io.updateInputs(inputs);
        newFrame = inputs.hasResult && inputs.frameTimestampMs != lastFrameMs;
        if (inputs.hasResult) lastFrameMs = inputs.frameTimestampMs;
    }

    public boolean isConnected() {
        return inputs.connected;
    }

    /** A valid result the Control Hub parsed recently (staleness within {@link FicBotConstants.Limelight}). */
    public boolean hasFreshResult() {
        return inputs.hasResult && inputs.stalenessMs <= FicBotConstants.Limelight.MAX_STALENESS_MS;
    }

    /** True on the first loop that reads a frame; polling faster than the camera repeats the last frame. */
    public boolean isNewFrame() {
        return newFrame;
    }

    public int[] visibleTagIds() {
        return inputs.tagIds.clone();
    }

    public boolean seesTag(int id) {
        return indexOf(id) >= 0;
    }

    /** tx of a tag in degrees (positive to the right of the image), or NaN if the tag is not in view. */
    public double tagTxDeg(int id) {
        int k = indexOf(id);
        return k < 0 ? Double.NaN : inputs.tagTxDeg[k];
    }

    /** ty of a tag in degrees (positive up), or NaN if the tag is not in view. */
    public double tagTyDeg(int id) {
        int k = indexOf(id);
        return k < 0 ? Double.NaN : inputs.tagTyDeg[k];
    }

    /** This loop's raw reading, for telemetry. */
    public LimelightIOInputs getInputs() {
        return inputs;
    }

    private int indexOf(int id) {
        if (!hasFreshResult()) return -1;
        for (int k = 0; k < inputs.tagIds.length; k++) {
            if (inputs.tagIds[k] == id) return k;
        }
        return -1;
    }
}
