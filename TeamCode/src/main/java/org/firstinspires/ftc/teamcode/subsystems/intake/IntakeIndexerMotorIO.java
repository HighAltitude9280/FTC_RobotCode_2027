package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Fic Bot intake and indexer: a 312 rpm motor drives both (48T pulley, both stages out at 15T), and optionally a second
 * motor on the same drive (16-dec: CH port 3, facing the first, so it turns the other way). Both get the same power.
 * Power control only; this class never touches the run mode (the second motor's encoder port carries the strafe pod).
 */
public class IntakeIndexerMotorIO implements IntakeIO {
    private final DcMotorEx motor;
    private final DcMotorEx motor2;   // null with one motor

    public IntakeIndexerMotorIO(HardwareMap hardwareMap, String motorName) {
        this(hardwareMap, motorName, null, FicBotConstants.IntakeIndexer.MOTOR2_DIRECTION);
    }

    public IntakeIndexerMotorIO(HardwareMap hardwareMap, String motorName, String motor2Name,
                                DcMotorSimple.Direction motor2Direction) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(FicBotConstants.IntakeIndexer.DIRECTION);
        motor.setZeroPowerBehavior(FicBotConstants.IntakeIndexer.ZERO_POWER_BEHAVIOR);
        if (motor2Name != null) {
            motor2 = hardwareMap.get(DcMotorEx.class, motor2Name);
            motor2.setDirection(motor2Direction);
            motor2.setZeroPowerBehavior(FicBotConstants.IntakeIndexer.ZERO_POWER_BEHAVIOR);
        } else {
            motor2 = null;
        }
    }

    @Override
    public void setIntakeMotorPower(double intakePower) {
        motor.setPower(intakePower);
        if (motor2 != null) motor2.setPower(intakePower);
    }
}
