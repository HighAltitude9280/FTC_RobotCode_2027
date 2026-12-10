package org.firstinspires.ftc.teamcode.subsystems.limelight;

/**
 * Limelight 3A behind an IO interface (real camera or simulator).
 *
 * <p>Use for BIOBUZZ (see the team knowledge base): pick and aim at the CELL from the tag ids and their tx/ty,
 * turned into the robot frame with {@link LimelightMount}. The 16 tags sit under the CELLs and move every time a HIVE
 * tips (manual 9.9) and Limelight publishes no BIOBUZZ field map, so the MegaTag2 pose is read only for telemetry: it
 * must not reset Pedro until a map per HIVE state exists and is checked on the field.
 */
public interface LimelightIO {
    void updateInputs(LimelightIOInputs inputs);

    void setPipeline(int index);

    /**
     * MegaTag2 needs the robot heading every loop, as a yaw in the field frame of the uploaded map (FTC frame, CCW
     * positive); from a Pedro heading use {@link LimelightMount#pedroToFtcYawDeg}. On the real camera this is a
     * blocking HTTP POST, so call it only while MegaTag2 is in use.
     */
    void setRobotYawDeg(double yawDeg);

    void start();

    void stop();
}
