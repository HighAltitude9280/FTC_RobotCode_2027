package org.firstinspires.ftc.teamcode.subsystems.intake;

import org.firstinspires.ftc.teamcode.constants.LowAltitudeConstants;

public class Intake {
    private final IntakeIO io;
    private final double inPower;
    private final double outPower;

    /** The v1 robot's powers. */
    public Intake(IntakeIO io) {
        this(io, LowAltitudeConstants.Intake.IN_POWER, LowAltitudeConstants.Intake.OUT_POWER);
    }

    public Intake(IntakeIO io, double inPower, double outPower) {
        this.io = io;
        this.inPower = inPower;
        this.outPower = outPower;
    }

    public void intakeIn() {
        io.setIntakeMotorPower(inPower);
    }

    public void intakeOut() {
        io.setIntakeMotorPower(outPower);
    }

    /** Any power, for test OpModes that tune it live (Panels). */
    public void setPower(double power) {
        io.setIntakeMotorPower(power);
    }

    /** Flip each intake motor against its configured direction (test OpModes tune it live in Panels). */
    public void setInverted(boolean motor1, boolean motor2) {
        io.setInverted(motor1, motor2);
    }

    public void stop() {
        io.stop();
    }
}
