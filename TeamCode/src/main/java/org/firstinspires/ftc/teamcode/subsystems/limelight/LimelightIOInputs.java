package org.firstinspires.ftc.teamcode.subsystems.limelight;

/**
 * One Limelight reading per loop. Angles in degrees; botpose in meters and degrees (field frame of the pipeline).
 *
 * <p>Frame age: {@code stalenessMs} only counts since the Control Hub parsed the last poll (SDK 12 source); the image is
 * about {@code stalenessMs + captureLatencyMs + targetingLatencyMs} old. Polling faster than the camera repeats the
 * same frame with the same {@code frameTimestampMs}: compare it with the previous loop's to know if the frame is new.
 */
public class LimelightIOInputs {
    public boolean connected = false;
    public boolean hasResult = false;
    public int pipelineIndex = -1;
    public double txDeg = 0.0;
    public double tyDeg = 0.0;
    public double areaPercent = 0.0;
    public int[] tagIds = new int[0];
    /** tx and ty of each tag in {@link #tagIds}, same order (degrees from the image centre). */
    public double[] tagTxDeg = new double[0];
    public double[] tagTyDeg = new double[0];
    /** Area of each tag in {@link #tagIds}, same order, as the SDK's FiducialResult.getTargetArea() gives it. */
    public double[] tagAreaPercent = new double[0];
    /** MegaTag2 pose: telemetry only until there is a field map for the current HIVE state (see {@link LimelightIO}). */
    public boolean hasBotpose = false;
    public double botposeXMeters = 0.0;
    public double botposeYMeters = 0.0;
    public double botposeYawDeg = 0.0;
    public int botposeTagCount = 0;
    public double botposeAvgDistMeters = 0.0;
    /** MegaTag1 pose (no robot yaw needed): logging only, for the same reason as the MegaTag2 pose. */
    public boolean hasBotposeMt1 = false;
    public double botposeMt1XMeters = 0.0;
    public double botposeMt1YMeters = 0.0;
    public double botposeMt1YawDeg = 0.0;
    public long stalenessMs = 0L;
    public double captureLatencyMs = 0.0;
    public double targetingLatencyMs = 0.0;
    public double frameTimestampMs = 0.0;
}
