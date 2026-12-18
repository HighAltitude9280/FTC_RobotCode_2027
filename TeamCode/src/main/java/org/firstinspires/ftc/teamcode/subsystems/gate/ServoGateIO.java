package org.firstinspires.ftc.teamcode.subsystems.gate;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

public class ServoGateIO implements GateIO {
    private final Servo servo;
    private boolean open = false;
    private double position;

    public ServoGateIO(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(Servo.class, servoName);
        setOpen(false);
    }

    @Override
    public void setOpen(boolean open) {
        this.open = open;
        position = open ? FicBotConstants.Gate.OPEN_POSITION : FicBotConstants.Gate.CLOSED_POSITION;
        servo.setPosition(position);
    }

    @Override
    public boolean isOpen() {
        return open;
    }

    @Override
    public double getPosition() {
        return position;
    }
}
