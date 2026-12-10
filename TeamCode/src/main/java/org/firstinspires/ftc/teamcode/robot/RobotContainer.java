package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.LowAltitudeConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.MecanumDrivetrainIO;
import org.firstinspires.ftc.teamcode.subsystems.feeder.MotorFeederIO;
import org.firstinspires.ftc.teamcode.subsystems.intake.MotorIntakeIO;
import org.firstinspires.ftc.teamcode.subsystems.kicker.ServoKickerIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.MotorShooterIO;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.kicker.Kicker;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

public class RobotContainer {

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Feeder feeder;
    public final Shooter shooter;
    public final Kicker kicker;

    public RobotContainer(HardwareMap hardwareMap) {
        MecanumDrivetrainIO drivetrainIO =
                new MecanumDrivetrainIO(
                        hardwareMap,
                        LowAltitudeConstants.Drivetrain.FRONT_LEFT_NAME,
                        LowAltitudeConstants.Drivetrain.FRONT_RIGHT_NAME,
                        LowAltitudeConstants.Drivetrain.BACK_LEFT_NAME,
                        LowAltitudeConstants.Drivetrain.BACK_RIGHT_NAME,
                        LowAltitudeConstants.Drivetrain.IMU_NAME);

        MotorIntakeIO intakeIO =
                new MotorIntakeIO(hardwareMap, LowAltitudeConstants.Intake.MOTOR_NAME);

        MotorFeederIO feederIO =
                new MotorFeederIO(hardwareMap, LowAltitudeConstants.Feeder.MOTOR_NAME);

        MotorShooterIO shooterIO =
                new MotorShooterIO(hardwareMap, LowAltitudeConstants.Shooter.MOTOR_NAME);

        ServoKickerIO kickerIO =
                new ServoKickerIO(hardwareMap, LowAltitudeConstants.Kicker.SERVO_NAME);

        drivetrain = new Drivetrain(drivetrainIO);
        intake = new Intake(intakeIO);
        feeder = new Feeder(feederIO);
        shooter = new Shooter(shooterIO);
        kicker = new Kicker(kickerIO);
    }

    public void periodic() {
        drivetrain.periodic();
        shooter.periodic();
    }

    public void stopAll() {
        drivetrain.stop();
        intake.stop();
        feeder.stop();
        shooter.stop();
        kicker.stop();
    }
}
