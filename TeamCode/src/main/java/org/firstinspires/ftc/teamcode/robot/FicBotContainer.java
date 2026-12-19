package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.limelight.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.scoop.Scoop;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterGains;

/**
 * The Fic Bot's subsystems, built on {@link FicBotHardware} (each device is constructed once, at init) with the
 * values of {@link FicBotConstants}. The v1 robot keeps {@link RobotContainer}.
 */
public class FicBotContainer {

    public final FicBotHardware hardware;
    public final Drivetrain drivetrain;
    public final Shooter shooter;
    public final Intake intake;
    public final Gate gate;
    public final Scoop scoop;
    public final Limelight limelight;

    public FicBotContainer(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    /** dualScoop: pala B with two servos (see {@link FicBotHardware}). */
    public FicBotContainer(HardwareMap hardwareMap, boolean dualScoop) {
        this(hardwareMap, dualScoop, true);
    }

    /** stowScoop false: the pala is not moved at construction (TeleOp Final: fully manual pala). */
    public FicBotContainer(HardwareMap hardwareMap, boolean dualScoop, boolean stowScoop) {
        hardware = new FicBotHardware(hardwareMap, dualScoop, stowScoop);

        drivetrain = new Drivetrain(hardware.drivetrain);
        shooter = new Shooter(hardware.shooter, ShooterGains.FIC_BOT);
        intake = new Intake(hardware.intakeIndexer,
                FicBotConstants.IntakeIndexer.IN_POWER, FicBotConstants.IntakeIndexer.OUT_POWER);
        gate = new Gate(hardware.gate);
        scoop = new Scoop(hardware.scoop);
        limelight = new Limelight(hardware.limelight);

        limelight.start();
    }

    /** Once per loop: reads the sensors and runs the flywheel's velocity loop. */
    public void periodic() {
        drivetrain.periodic();
        shooter.periodic();
        limelight.periodic();
    }

    /** Stops every motor and closes the gate so no ball reaches the flywheel. */
    public void stopAll() {
        drivetrain.stop();
        intake.stop();
        shooter.stop();
        gate.close();
        limelight.stop();
    }
}
