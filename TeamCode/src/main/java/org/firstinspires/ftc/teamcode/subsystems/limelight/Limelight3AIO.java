package org.firstinspires.ftc.teamcode.subsystems.limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

import java.util.List;

/**
 * Limelight 3A through the FTC SDK driver (USB). tx and ty come out in the mount's frame (tx positive to the right of the
 * image, ty up): with {@link FicBotConstants.Limelight#CAMERA_ROLL_DEG} at 180 (the image arrives rotated half a turn)
 * both are negated here, so everything downstream reads the same angles as with an upright camera. Only 0 and 180 are
 * supported.
 */
public class Limelight3AIO implements LimelightIO {
    private final Limelight3A limelight;
    /** -1 when the image arrives rotated 180 deg (CAMERA_ROLL_DEG), else +1. */
    static final double ROLL_SIGN = Math.abs(Math.IEEEremainder(FicBotConstants.Limelight.CAMERA_ROLL_DEG, 360.0)) > 90.0 ? -1.0 : 1.0;

    public Limelight3AIO(HardwareMap hardwareMap, String name) {
        limelight = hardwareMap.get(Limelight3A.class, name);
        limelight.setPollRateHz(FicBotConstants.Limelight.POLL_RATE_HZ);   // must come before start() (SDK 12 javadoc)
        limelight.pipelineSwitch(FicBotConstants.Limelight.APRILTAG_PIPELINE);
    }

    @Override
    public void updateInputs(LimelightIOInputs inputs) {
        inputs.connected = limelight.isConnected();
        LLResult result = limelight.getLatestResult();
        inputs.hasResult = result != null && result.isValid();
        if (!inputs.hasResult) {
            inputs.tagIds = new int[0];
            inputs.tagTxDeg = new double[0];
            inputs.tagTyDeg = new double[0];
            inputs.tagAreaPercent = new double[0];
            inputs.hasBotpose = false;
            inputs.hasBotposeMt1 = false;
            inputs.botposeTagCount = 0;
            return;
        }
        inputs.pipelineIndex = result.getPipelineIndex();
        inputs.txDeg = ROLL_SIGN * result.getTx();
        inputs.tyDeg = ROLL_SIGN * result.getTy();
        inputs.areaPercent = result.getTa();
        inputs.stalenessMs = result.getStaleness();
        inputs.captureLatencyMs = result.getCaptureLatency();
        inputs.targetingLatencyMs = result.getTargetingLatency();
        inputs.frameTimestampMs = result.getTimestamp();

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        int n = tags == null ? 0 : tags.size();
        inputs.tagIds = new int[n];
        inputs.tagTxDeg = new double[n];
        inputs.tagTyDeg = new double[n];
        inputs.tagAreaPercent = new double[n];
        for (int k = 0; k < n; k++) {
            LLResultTypes.FiducialResult t = tags.get(k);
            inputs.tagIds[k] = t.getFiducialId();
            inputs.tagTxDeg[k] = ROLL_SIGN * t.getTargetXDegrees();
            inputs.tagTyDeg[k] = ROLL_SIGN * t.getTargetYDegrees();
            inputs.tagAreaPercent[k] = t.getTargetArea();
        }

        Pose3D pose = result.getBotpose_MT2();
        inputs.botposeTagCount = result.getBotposeTagCount();
        inputs.botposeAvgDistMeters = result.getBotposeAvgDist();
        inputs.hasBotpose = pose != null && inputs.botposeTagCount > 0;   // the SDK returns a zero pose with no tags
        if (inputs.hasBotpose) {
            Position p = pose.getPosition().toUnit(DistanceUnit.METER);
            inputs.botposeXMeters = p.x;
            inputs.botposeYMeters = p.y;
            inputs.botposeYawDeg = pose.getOrientation().getYaw(AngleUnit.DEGREES);
        }
        Pose3D mt1 = result.getBotpose();
        inputs.hasBotposeMt1 = mt1 != null && inputs.botposeTagCount > 0;
        if (inputs.hasBotposeMt1) {
            Position p = mt1.getPosition().toUnit(DistanceUnit.METER);
            inputs.botposeMt1XMeters = p.x;
            inputs.botposeMt1YMeters = p.y;
            inputs.botposeMt1YawDeg = mt1.getOrientation().getYaw(AngleUnit.DEGREES);
        }
    }

    /**
     * Saves the current camera frame on the Limelight under {@code name} (SDK 12 {@code Limelight3A.captureSnapshot});
     * it is an HTTP call to the camera, so use it only from test OpModes, never in a control loop.
     */
    public boolean captureSnapshot(String name) {
        return limelight.captureSnapshot(name);
    }

    @Override
    public void setPipeline(int index) {
        limelight.pipelineSwitch(index);
    }

    @Override
    public void setRobotYawDeg(double yawDeg) {
        limelight.updateRobotOrientation(yawDeg);
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}
