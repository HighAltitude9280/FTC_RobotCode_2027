package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.composite.IntakingSequenceCommands;
import org.firstinspires.ftc.teamcode.commands.composite.ShootingSequenceCommands;
import org.firstinspires.ftc.teamcode.subsystems.shooter.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.constants.LowAltitudeConstants;
import org.firstinspires.ftc.teamcode.subsystems.feeder.MotorFeederIO;
import org.firstinspires.ftc.teamcode.subsystems.intake.MotorIntakeIO;
import org.firstinspires.ftc.teamcode.subsystems.kicker.ServoKickerIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.MotorShooterIO;
import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.kicker.Kicker;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

@Configurable
@TeleOp(name = "Shooter PIDF Tuning", group = "Tuning")
public class ShooterPIDFTuning extends LinearOpMode {
    private static final double TARGET_RPM_STEP = 50.0;
    private static final double MAX_TARGET_RPM = 3000.0;

    public static double targetRPM = LowAltitudeConstants.Shooter.TARGET_RPM;

    private TuningMode tuningMode = TuningMode.IDLE;
    private boolean previousDpadUp;
    private boolean previousDpadDown;

    @Override
    public void runOpMode() {

        Scheduler.reset();

        MotorShooterIO shooterIO =
                new MotorShooterIO(hardwareMap, LowAltitudeConstants.Shooter.MOTOR_NAME);
        MotorIntakeIO intakeIO =
                new MotorIntakeIO(hardwareMap, LowAltitudeConstants.Intake.MOTOR_NAME);
        MotorFeederIO feederIO =
                new MotorFeederIO(hardwareMap, LowAltitudeConstants.Feeder.MOTOR_NAME);
        ServoKickerIO kickerIO =
                new ServoKickerIO(hardwareMap, LowAltitudeConstants.Kicker.SERVO_NAME);

        Shooter shooter = new Shooter(shooterIO);
        Intake intake = new Intake(intakeIO);
        Feeder feeder = new Feeder(feederIO);
        Kicker kicker = new Kicker(kickerIO);

        Command shooterTuningCommand = ShooterCommands.runAtRPM(
                shooter,
                () -> targetRPM
        );
        Command intakingSequenceCommand = IntakingSequenceCommands.intakingSequence(
                feeder,
                intake,
                kicker
        );
        Command feedWhenReadyCommand = ShootingSequenceCommands.feedWhenReady(
                feeder,
                intake,
                kicker,
                shooter
        );

        TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addLine("Ajuste del shooter listo: Shooter PIDF Tuning.");
        telemetry.addLine("A: activar solamente el shooter.");
        telemetry.addLine("X: ejecutar la secuencia de intake.");
        telemetry.addLine("Y: ejecutar la secuencia de disparo.");
        telemetry.addLine("B: detener todos los mecanismos.");
        telemetry.addLine("D-pad arriba/abajo: modificar el target en 50 RPM.");
        telemetry.update();

        try {
            waitForStart();

            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;

            while (opModeIsActive()) {
                updateTargetRPM();
                updateTuningMode(
                        shooterTuningCommand,
                        intakingSequenceCommand,
                        feedWhenReadyCommand
                );

                Scheduler.execute();

                shooter.periodic();

                panelsTelemetry.addData("Tuning Mode", tuningMode);

                panelsTelemetry.addData("Shooter Enabled", shooterTuningCommand.isScheduled());

                panelsTelemetry.addData("Intaking Sequence", intakingSequenceCommand.isScheduled());

                panelsTelemetry.addData("Feed When Ready", feedWhenReadyCommand.isScheduled());

                panelsTelemetry.addData("Shooter Target RPM", shooter.getTargetRPM());

                panelsTelemetry.addData("Shooter Current RPM", shooter.getCurrentRPM());

                panelsTelemetry.addData("Shooter RPM Error", shooter.getRPMError());

                panelsTelemetry.addData("Shooter Ready", shooter.isAtTargetRPM());

                panelsTelemetry.addData("Shooter P", LowAltitudeConstants.Shooter.kP);

                panelsTelemetry.addData("Shooter I", LowAltitudeConstants.Shooter.kI);

                panelsTelemetry.addData("Shooter D", LowAltitudeConstants.Shooter.kD);

                panelsTelemetry.addData("Shooter F", LowAltitudeConstants.Shooter.kF);

                panelsTelemetry.update(telemetry);
            }
        } finally {
            cancelIfScheduled(shooterTuningCommand);
            cancelIfScheduled(intakingSequenceCommand);
            cancelIfScheduled(feedWhenReadyCommand);

            shooter.stop();
            intake.stop();
            feeder.stop();
            kicker.stop();

            Scheduler.reset();
        }
    }

    private void updateTargetRPM() {
        targetRPM = Math.max(0.0, Math.min(MAX_TARGET_RPM, targetRPM));

        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;

        if (currentDpadUp && !previousDpadUp && !currentDpadDown) {
            targetRPM = Math.min(MAX_TARGET_RPM, targetRPM + TARGET_RPM_STEP);
        } else if (currentDpadDown && !previousDpadDown && !currentDpadUp) {
            targetRPM = Math.max(0.0, targetRPM - TARGET_RPM_STEP);
        }

        previousDpadUp = currentDpadUp;
        previousDpadDown = currentDpadDown;
    }

    private void updateTuningMode(
            Command shooterTuningCommand,
            Command intakingSequenceCommand,
            Command feedWhenReadyCommand
    ) {
        TuningMode requestedMode = tuningMode;

        if (gamepad1.b) {
            requestedMode = TuningMode.IDLE;
        } else if (gamepad1.y) {
            requestedMode = TuningMode.SHOOTING_SEQUENCE;
        } else if (gamepad1.x) {
            requestedMode = TuningMode.INTAKING;
        } else if (gamepad1.a) {
            requestedMode = TuningMode.SHOOTER_ONLY;
        }

        if (requestedMode == tuningMode) {
            return;
        }

        cancelIfScheduled(shooterTuningCommand);
        cancelIfScheduled(intakingSequenceCommand);
        cancelIfScheduled(feedWhenReadyCommand);

        tuningMode = requestedMode;

        if (tuningMode == TuningMode.SHOOTER_ONLY) {
            shooterTuningCommand.schedule();
        } else if (tuningMode == TuningMode.INTAKING) {
            intakingSequenceCommand.schedule();
        } else if (tuningMode == TuningMode.SHOOTING_SEQUENCE) {
            shooterTuningCommand.schedule();
            feedWhenReadyCommand.schedule();
        }
    }

    private void cancelIfScheduled(Command command) {
        if (command.isScheduled()) {
            command.cancel();
        }
    }

    private enum TuningMode {
        IDLE,
        SHOOTER_ONLY,
        INTAKING,
        SHOOTING_SEQUENCE
    }
}
