package org.firstinspires.ftc.teamcode.controllerProfiles;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

public class FicOperatorProfile {

    private final Gamepad gamepad;
    private final Command resetYawCommand;

    private boolean previousOptions = false;

    public FicOperatorProfile(
            Gamepad gamepad,
            FicBotContainer robot
    ) {
        this.gamepad = gamepad;

        resetYawCommand = instant(robot.drivetrain::resetYaw);
    }

    public boolean isReverseRequested() {
        return gamepad.left_bumper;
    }

    public void update() {
        boolean currentOptions = gamepad.options;

        if (currentOptions && !previousOptions) {
            resetYawCommand.schedule();
        }

        previousOptions = currentOptions;
    }

    public void stop() {
        if (resetYawCommand.isScheduled()) {
            resetYawCommand.cancel();
        }
    }
}
