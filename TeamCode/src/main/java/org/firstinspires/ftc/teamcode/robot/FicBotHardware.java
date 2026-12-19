package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.MecanumDrivetrainIO;
import org.firstinspires.ftc.teamcode.subsystems.gate.ServoGateIO;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeIndexerMotorIO;
import org.firstinspires.ftc.teamcode.subsystems.limelight.Limelight3AIO;
import org.firstinspires.ftc.teamcode.subsystems.scoop.ServoScoopIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.TwinMotorShooterIO;

/**
 * Builds every Fic Bot hardware IO from the names in {@link FicBotConstants} (single source: the team knowledge base).
 *
 * <p>IO layer only (plan step 3.1). Subsystems and commands come in later steps and take these IOs, the same way
 * {@link RobotContainer} wires the v1 robot. Constructing this class touches every device once, so a wrong or missing
 * name fails here, at init, instead of mid-match.
 */
public class FicBotHardware {

    public final MecanumDrivetrainIO drivetrain;
    public final TwinMotorShooterIO shooter;
    public final IntakeIndexerMotorIO intakeIndexer;
    public final ServoGateIO gate;
    public final ServoScoopIO scoop;
    public final Limelight3AIO limelight;

    public FicBotHardware(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    /** dualScoop: pala B, two servos ({@link FicBotConstants.Scoop#RIGHT_SERVO_NAME} is only requested then). */
    public FicBotHardware(HardwareMap hardwareMap, boolean dualScoop) {
        this(hardwareMap, dualScoop, true);
    }

    /** stowScoop false: the pala servo is not written at construction (TeleOp Final's manual pala). */
    public FicBotHardware(HardwareMap hardwareMap, boolean dualScoop, boolean stowScoop) {
        drivetrain =
                new MecanumDrivetrainIO(
                        hardwareMap,
                        FicBotConstants.Drivetrain.FRONT_LEFT_NAME,
                        FicBotConstants.Drivetrain.FRONT_RIGHT_NAME,
                        FicBotConstants.Drivetrain.BACK_LEFT_NAME,
                        FicBotConstants.Drivetrain.BACK_RIGHT_NAME,
                        FicBotConstants.Drivetrain.IMU_NAME,
                        FicBotConstants.Drivetrain.IMU_LOGO,
                        FicBotConstants.Drivetrain.IMU_USB);

        shooter =
                new TwinMotorShooterIO(
                        hardwareMap,
                        FicBotConstants.Shooter.LEADER_NAME,
                        FicBotConstants.Shooter.FOLLOWER_NAME);

        intakeIndexer = new IntakeIndexerMotorIO(hardwareMap, FicBotConstants.IntakeIndexer.MOTOR_NAME,
                FicBotConstants.IntakeIndexer.MOTOR2_NAME, FicBotConstants.IntakeIndexer.MOTOR2_DIRECTION);
        gate = new ServoGateIO(hardwareMap, FicBotConstants.Gate.SERVO_NAME);
        scoop = dualScoop
                ? new ServoScoopIO(hardwareMap, FicBotConstants.Scoop.SERVO_NAME, FicBotConstants.Scoop.RIGHT_SERVO_NAME, stowScoop)
                : new ServoScoopIO(hardwareMap, FicBotConstants.Scoop.SERVO_NAME, null, stowScoop);
        limelight = new Limelight3AIO(hardwareMap, FicBotConstants.Limelight.NAME);
    }
}
