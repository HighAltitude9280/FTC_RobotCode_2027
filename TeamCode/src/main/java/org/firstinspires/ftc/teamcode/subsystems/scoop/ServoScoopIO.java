package org.firstinspires.ftc.teamcode.subsystems.scoop;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * One servo (pala A) or two facing each other (pala B, the right one reversed), driven to the same position.
 * The positions are read from {@link FicBotConstants.Scoop} on every deploy/stow, so a Panels change applies on the
 * next LB (pala A: STOWED/DEPLOYED_POSITION; pala B: DUAL_STOWED/DUAL_DEPLOYED_POSITION).
 */
public class ServoScoopIO implements ScoopIO {
    private final Servo servo;
    private final Servo right;
    private boolean isDeployed = false;
    private double position;

    public ServoScoopIO(HardwareMap hardwareMap, String servoName) {
        this(hardwareMap, servoName, null);
    }

    /** rightName null = one servo (pala A); otherwise pala B with both servos. */
    public ServoScoopIO(HardwareMap hardwareMap, String servoName, String rightName) {
        servo = hardwareMap.get(Servo.class, servoName);
        if (rightName != null) {
            right = hardwareMap.get(Servo.class, rightName);
            right.setDirection(Servo.Direction.REVERSE);
        } else {
            right = null;
        }
        setDeployed(false);
    }

    @Override
    public void setDeployed(boolean deployed) {
        this.isDeployed = deployed;
        if (right != null) {
            position = deployed ? FicBotConstants.Scoop.DUAL_DEPLOYED_POSITION : FicBotConstants.Scoop.DUAL_STOWED_POSITION;
        } else {
            position = deployed ? FicBotConstants.Scoop.DEPLOYED_POSITION : FicBotConstants.Scoop.STOWED_POSITION;
        }
        servo.setPosition(position);
        if (right != null) right.setPosition(position);
    }

    @Override
    public boolean isDeployed() {
        return isDeployed;
    }

    @Override
    public double getPosition() {
        return position;
    }

    public boolean isDual() {
        return right != null;
    }
}
