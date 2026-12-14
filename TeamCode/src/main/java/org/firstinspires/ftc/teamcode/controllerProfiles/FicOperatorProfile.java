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
    // [supuesto] 2090 RPM from the simulated autonomous preload.
    // Assumes shooter efficiency eta = 0.50; recalibrate in 4.2.
    public static double NEAR_RPM = 2090.0;
    // [supuesto] 2135 RPM from the simulated shooting table at 1.1 m.
    // Assumes shooter efficiency eta = 0.50; recalibrate in 4.2.
    public static double MID_RPM = 2135.0;
    // [supuesto] 2287 RPM from the simulated shooting table at 1.3 m.
    // Assumes shooter efficiency eta = 0.50; recalibrate in 4.2.
    public static double FAR_RPM = 2287.0;

    private double requestedRPM = 0.0;

    public enum CellOverride { AUTO, A, B }

    private CellOverride cellOverride = CellOverride.AUTO;
    private double fudgeScale = 1.0;
    private boolean previousUp = false;
    private boolean previousDown = false;

    public CellOverride getCellOverride() {
        return cellOverride;
    }

    public double getFudgeScale() {
        return fudgeScale;
    }

    private void updateShotSettings() {
        if (gamepad.dpad_left && gamepad.dpad_right) {
            cellOverride = CellOverride.AUTO;
        } else if (gamepad.dpad_left) {
            cellOverride = CellOverride.A;
        } else if (gamepad.dpad_right) {
            cellOverride = CellOverride.B;
        }

        boolean up = gamepad.dpad_up;
        boolean down = gamepad.dpad_down;

        if (up && down) {
            fudgeScale = 1.0;
        } else if (up && !previousUp) {
            fudgeScale = Math.min(1.30, fudgeScale + 0.01);
        } else if (down && !previousDown) {
            fudgeScale = Math.max(0.80, fudgeScale - 0.01);
        }

        previousUp = up;
        previousDown = down;
    }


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
        updateShotSettings();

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
