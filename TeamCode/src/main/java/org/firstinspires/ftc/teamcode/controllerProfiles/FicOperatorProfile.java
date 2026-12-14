package org.firstinspires.ftc.teamcode.controllerProfiles;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.subsystems.shooter.commands.ShooterCommands;

public class FicOperatorProfile {

    private final Gamepad gamepad;
    private final Command resetYawCommand;
    private final Command manualShooterCommand;

    // Temporary fallback validated in the preload AUTO simulation.
    private static final double MANUAL_SHOOT_RPM = 2090.0;
    private boolean previousA = false;

    private boolean previousOptions = false;

    public FicOperatorProfile(
            Gamepad gamepad,
            FicBotContainer robot
    ) {
        this.gamepad = gamepad;

        manualShooterCommand = ShooterCommands.runAtRPM(
                robot.shooter, MANUAL_SHOOT_RPM);

        resetYawCommand = instant(robot.drivetrain::resetYaw);
    }

    public boolean isReverseRequested() {
        return gamepad.left_bumper;
    }

    public boolean isAutoCancelRequested() {
        return gamepad.b;
    }

    public void update(boolean automatic) {

        boolean currentA = gamepad.a && !automatic && !gamepad.b;

        if (currentA && !previousA) {
            manualShooterCommand.schedule();
        } else if (!currentA && previousA) {
            manualShooterCommand.cancel();
        }

        previousA = currentA;
        boolean currentOptions = gamepad.options;

        if (currentOptions && !previousOptions && !automatic) {
            resetYawCommand.schedule();
        }

        previousOptions = currentOptions;
    }

    public void stop() {

        if (manualShooterCommand.isScheduled()) {
            manualShooterCommand.cancel();
        }
        if (resetYawCommand.isScheduled()) {
            resetYawCommand.cancel();
        }
    }
}
