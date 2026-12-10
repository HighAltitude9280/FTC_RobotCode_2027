package org.firstinspires.ftc.teamcode.controllerProfiles;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.commands.composite.IntakingSequenceCommands;
import org.firstinspires.ftc.teamcode.commands.composite.ShootingSequenceCommands;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.subsystems.kicker.commands.KickerCommands;
import org.firstinspires.ftc.teamcode.subsystems.shooter.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.constants.LowAltitudeConstants;
import org.firstinspires.ftc.teamcode.robot.RobotContainer;

public class BeedrillStateProfile implements ControlProfile {
    private static final int STATE_RUMBLE_MS = 200;
    private static final double SHOOTER_RPM_STEP = 50.0;
    private static final double SHOOTER_MAX_RPM = 3000.0;

    private final Gamepad chassisOp;
    private final Gamepad subsystemsOp;
    private final Command driveCommand;
    private final Command resetYawCommand;
    private final Command shooterCommand;
    private final Command intakingSequence;
    private final Command outtakingSequence;
    private final Command kickInCommand;
    private final Command feedWhenReadyCommand;

    private MatchState matchState = MatchState.IDLE;
    private Command activeMechanismCommand;
    private boolean previousOptions;
    private boolean previousA;
    private boolean previousY;
    private boolean previousX;
    private boolean previousDpadLeft;
    private boolean previousDpadUp;
    private boolean previousDpadDown;
    private double shootingFarTargetRPM = LowAltitudeConstants.Shooter.TARGET_RPM;
    private double shootingCloseTargetRPM = LowAltitudeConstants.Shooter.CLOSE_TARGET_RPM;

    public BeedrillStateProfile(
            Gamepad gamepad1,
            Gamepad gamepad2,
            RobotContainer robot
    ) {
        chassisOp = gamepad1;
        subsystemsOp = gamepad2;

        driveCommand = DrivetrainCommands.driveRobotCentric(
                robot.drivetrain,
                this::getDriverForward,
                this::getDriverStrafe,
                this::getDriverTurn
        );
        resetYawCommand = instant(robot.drivetrain::resetYaw);
        shooterCommand = ShooterCommands.runAtRPM(
                robot.shooter,
                () -> matchState == MatchState.INTAKING
                        ? LowAltitudeConstants.Shooter.INTAKING_TARGET_RPM
                        : matchState == MatchState.SHOOTING_CLOSE
                                ? shootingCloseTargetRPM
                                : shootingFarTargetRPM
        );
        intakingSequence = IntakingSequenceCommands.intakingSequence(
                robot.feeder,
                robot.intake,
                robot.kicker
        );
        outtakingSequence = IntakingSequenceCommands.outtakingSequence(
                robot.feeder,
                robot.intake,
                robot.kicker
        );
        kickInCommand = KickerCommands.kickIn(robot.kicker);
        feedWhenReadyCommand = ShootingSequenceCommands.feedWhenReady(
                robot.feeder,
                robot.intake,
                robot.kicker,
                robot.shooter
        );
    }

    @Override
    public double getDriverStrafe() {
        return chassisOp.left_stick_x;
    }

    @Override
    public double getDriverForward() {
        return -chassisOp.left_stick_y;
    }

    @Override
    public double getDriverTurn() {
        return chassisOp.right_stick_x;
    }

    public MatchState getMatchState() {
        return matchState;
    }

    @Override
    public void start() {
        matchState = MatchState.IDLE;
        shootingFarTargetRPM = LowAltitudeConstants.Shooter.TARGET_RPM;
        shootingCloseTargetRPM = LowAltitudeConstants.Shooter.CLOSE_TARGET_RPM;
        previousDpadLeft = subsystemsOp.dpad_left;
        previousDpadUp = subsystemsOp.dpad_up;
        previousDpadDown = subsystemsOp.dpad_down;
        driveCommand.schedule();
    }

    @Override
    public void update() {
        updateChassisOp();
        updateMatchState();
        updateShootingTargetRPM();
        updateShooter();
        updateMechanisms();
    }

    @Override
    public void stop() {
        cancelIfScheduled(activeMechanismCommand);
        activeMechanismCommand = null;
        cancelIfScheduled(shooterCommand);
        cancelIfScheduled(resetYawCommand);
        cancelIfScheduled(driveCommand);
    }

    private void updateChassisOp() {
        boolean currentOptions = chassisOp.options;

        if (currentOptions && !previousOptions) {
            cancelIfScheduled(resetYawCommand);
            resetYawCommand.schedule();
        }
        previousOptions = currentOptions;
    }

    private void updateMatchState() {
        boolean currentA = subsystemsOp.a;
        boolean currentY = subsystemsOp.y;
        boolean currentX = subsystemsOp.x;
        boolean currentB = subsystemsOp.b;

        if (currentA && !previousA) {
            selectState(MatchState.INTAKING);
        } else if (currentY && !previousY) {
            selectState(MatchState.SHOOTING_FAR);
        } else if (currentX && !previousX) {
            selectState(MatchState.IDLE);
        } else if (currentB && !previousDpadLeft) {
            selectState(MatchState.SHOOTING_CLOSE);
        }

        previousA = currentA;
        previousY = currentY;
        previousX = currentX;
        previousDpadLeft = currentB;
    }

    private void updateShootingTargetRPM() {
        boolean currentDpadUp = subsystemsOp.dpad_up;
        boolean currentDpadDown = subsystemsOp.dpad_down;
        double shootingTargetRPM = matchState == MatchState.SHOOTING_CLOSE
                ? shootingCloseTargetRPM
                : shootingFarTargetRPM;

        if (currentDpadUp && !previousDpadUp && !currentDpadDown) {
            shootingTargetRPM = Math.min(
                    SHOOTER_MAX_RPM,
                    shootingTargetRPM + SHOOTER_RPM_STEP
            );
        } else if (currentDpadDown && !previousDpadDown && !currentDpadUp) {
            shootingTargetRPM = Math.max(0.0, shootingTargetRPM - SHOOTER_RPM_STEP);
        }

        if (matchState == MatchState.SHOOTING_CLOSE) {
            shootingCloseTargetRPM = shootingTargetRPM;
        } else {
            shootingFarTargetRPM = shootingTargetRPM;
        }

        previousDpadUp = currentDpadUp;
        previousDpadDown = currentDpadDown;
    }

    private void selectState(MatchState newState) {
        matchState = newState;
        subsystemsOp.rumble(STATE_RUMBLE_MS);
    }

    private void updateShooter() {
        if (matchState == MatchState.INTAKING
                || matchState == MatchState.SHOOTING_FAR
                || matchState == MatchState.SHOOTING_CLOSE) {
            scheduleIfNeeded(shooterCommand);
        } else {
            cancelIfScheduled(shooterCommand);
        }
    }

    private void updateMechanisms() {
        Command desiredCommand = getDesiredMechanismCommand();

        if (desiredCommand != activeMechanismCommand) {
            cancelIfScheduled(activeMechanismCommand);
            activeMechanismCommand = desiredCommand;
        }

        scheduleIfNeeded(activeMechanismCommand);
    }

    private Command getDesiredMechanismCommand() {
        if (subsystemsOp.left_bumper) {
            return outtakingSequence;
        }
        if (subsystemsOp.b) {
            return kickInCommand;
        }
        if (matchState == MatchState.INTAKING) {
            return intakingSequence;
        }
        if (matchState == MatchState.SHOOTING_FAR || matchState == MatchState.SHOOTING_CLOSE) {
            return feedWhenReadyCommand;
        }
        if (matchState == MatchState.IDLE && subsystemsOp.right_bumper) {
            return intakingSequence;
        }
        return null;
    }

    private void scheduleIfNeeded(Command command) {
        if (command != null && !command.isScheduled()) {
            command.schedule();
        }
    }

    private void cancelIfScheduled(Command command) {
        if (command != null && command.isScheduled()) {
            command.cancel();
        }
    }

    @Override
    public void configureButtonBinding(RobotContainer robot) {
    }
}
