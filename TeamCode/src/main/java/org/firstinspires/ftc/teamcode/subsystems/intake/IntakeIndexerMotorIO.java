package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;

/**
 * Fic Bot intake and indexer: one 312 rpm motor drives both (48T pulley, both stages out at 15T). Power control only;
 * its encoder port is not used (the strafe pod reads CH port 3, odoStrafe); this class never touches the run mode.
 */
public class IntakeIndexerMotorIO implements IntakeIO {
    private final DcMotorEx motor;

    public IntakeIndexerMotorIO(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(FicBotConstants.IntakeIndexer.DIRECTION);
        motor.setZeroPowerBehavior(FicBotConstants.IntakeIndexer.ZERO_POWER_BEHAVIOR);
    }

    @Override
    public void setIntakeMotorPower(double intakePower) {
        motor.setPower(intakePower);
    }
}
