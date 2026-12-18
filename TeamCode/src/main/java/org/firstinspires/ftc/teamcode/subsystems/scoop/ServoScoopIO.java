package org.firstinspires.ftc.teamcode.subsystems.scoop;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/** One servo (pala A) or two facing each other (pala B, the right one reversed), driven to the same position. */
public class ServoScoopIO implements ScoopIO {
    private final Servo servo;
    private final Servo right;
    private final double stowed, deployed;
    private boolean isDeployed = false;
    private double position;

    public ServoScoopIO(HardwareMap hardwareMap, String servoName) {
        this(hardwareMap, servoName, null,
                FicBotConstants.Scoop.STOWED_POSITION, FicBotConstants.Scoop.DEPLOYED_POSITION);
    }

    /** rightName null = one servo. */
    public ServoScoopIO(HardwareMap hardwareMap, String servoName, String rightName, double stowed, double deployed) {
        this.stowed = stowed;
        this.deployed = deployed;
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
        position = deployed ? this.deployed : stowed;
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
