package org.firstinspires.ftc.teamcode.subsystems.scoop;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

public class ServoScoopIO implements ScoopIO {
    private final Servo servo;
    private boolean deployed = false;

    public ServoScoopIO(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(Servo.class, servoName);
        setDeployed(false);
    }

    @Override
    public void setDeployed(boolean deployed) {
        this.deployed = deployed;
        servo.setPosition(
                deployed ? FicBotConstants.Scoop.DEPLOYED_POSITION : FicBotConstants.Scoop.STOWED_POSITION);
    }

    @Override
    public boolean isDeployed() {
        return deployed;
    }
}
