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

    // Provisional twin presets; calibrate against the physical shooter.
    public static double NEAR_RPM = 2090.0;
    public static double MID_RPM = 2135.0;
    public static double FAR_RPM = 2287.0;

    private double requestedRPM = 0.0;

    public double getRequestedRPM() {
        return requestedRPM;
    }

    private boolean previousOptions = false;

    public FicOperatorProfile(
            Gamepad gamepad,
            FicBotContainer robot
    ) {
        this.gamepad = gamepad;

        manualShooterCommand = ShooterCommands.runAtRPM(
                robot.shooter, this::getRequestedRPM);

        resetYawCommand = instant(robot.drivetrain::resetYaw);
    }

    public boolean isReverseRequested() {
        return gamepad.left_bumper;
    }

    public boolean isAutoCancelRequested() {
        return gamepad.b;
    }

    public void update(boolean automatic) {

        requestedRPM = automatic || gamepad.b ? 0.0
                : gamepad.y ? FAR_RPM
                : gamepad.x ? MID_RPM
                : gamepad.a ? NEAR_RPM : 0.0;

        if (requestedRPM > 0.0) {
            if (!manualShooterCommand.isScheduled()) {
                manualShooterCommand.schedule();
            }
        } else if (manualShooterCommand.isScheduled()) {
            manualShooterCommand.cancel();
        }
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
