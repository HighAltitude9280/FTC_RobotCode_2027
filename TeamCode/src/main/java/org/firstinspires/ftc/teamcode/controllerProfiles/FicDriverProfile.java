package org.firstinspires.ftc.teamcode.controllerProfiles;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.fic.FlowerScoopManeuver;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.subsystems.intake.commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.commands.DrivetrainCommands;

public class FicDriverProfile {

    private final Gamepad gamepad;
    private final FicBotContainer robot;
    private final Command driveCommand;
    private double manualGateRPM = 0.0;

    private final Command intakeInCommand;
    private final Command intakeOutCommand;

    private int intakeMode = 0;
    private final Command resetYawCommand;
    private final Command toggleScoopCommand;

    private boolean previousOptions = false;
    private boolean previousLB = false;
    private boolean previousA = false;

    private FlowerScoopManeuver flowerPickup = null;
    private final ElapsedTime flowerClock = new ElapsedTime();
    private String flowerLeg = "-";

    public FicDriverProfile(
            Gamepad gamepad,
            FicBotContainer robot
    ) {
        this.gamepad = gamepad;
        this.robot = robot;

        intakeInCommand = IntakeCommands.intakeIn(robot.intake);
        intakeOutCommand = IntakeCommands.intakeOut(robot.intake);

        driveCommand = DrivetrainCommands.driveFieldCentric(
                robot.drivetrain,
                this::getDriverForward,
                this::getDriverStrafe,
                this::getDriverTurn
        );

        resetYawCommand = instant(robot.drivetrain::resetYaw);
        toggleScoopCommand = instant(robot.scoop::toggle);
    }

    public double getDriverForward() {
        return -gamepad.left_stick_y * getDriveScale();
    }

    public double getDriverStrafe() {
        return gamepad.left_stick_x * getDriveScale();
    }

    public double getDriverTurn() {
        return gamepad.right_stick_x * getDriveScale();
    }

    private double getDriveScale() {
        if (!gamepad.b) {
            return 1.0;
        }

        double forward = -gamepad.left_stick_y;
        double strafe = gamepad.left_stick_x;
        double turn = gamepad.right_stick_x;
        double heading = robot.drivetrain.getFieldHeadingRadians();

        double robotStrafe =
                strafe * Math.cos(-heading)
                - forward * Math.sin(-heading);

        double robotForward =
                strafe * Math.sin(-heading)
                + forward * Math.cos(-heading);

        double magnitude = Math.max(1.0,
                Math.abs(robotStrafe)
                + Math.abs(robotForward)
                + Math.abs(turn));

        return 0.5 / magnitude;
    }

    public void start() {
        driveCommand.schedule();
    }

    public boolean isAutoShootRequested() {
        return gamepad.right_trigger > 0.2;
    }

    public boolean isGateOverrideRequested() {
        return gamepad.right_bumper;
    }

    public void suspendManual() {
        if (driveCommand.isScheduled()) {
            driveCommand.cancel();
        }
        updateIntakeStop();
    }

    public void update(boolean automatic) {

        boolean currentOptions = gamepad.options;
        boolean currentLB = gamepad.left_bumper;

        if (currentOptions && !previousOptions && !automatic) {
            resetYawCommand.schedule();
        }

        if (currentLB && !previousLB) {
            toggleScoopCommand.schedule();
        }

        previousOptions = currentOptions;
        previousLB = currentLB;
    }

    /**
     * Driver A held: the pala pickup at a FLOWER ({@link FlowerScoopManeuver}, values in Panels as
     * FicBotConstants.FlowerPickup), robot-centric and open loop, from square to the FLOWER about START_GAP_M away.
     * Starts on the press; releasing A, or blocked (AutoShoot, the operator's cancel or reverse), stops the robot and
     * hands the sticks back. The pala stays where it is (LB raises it; back out first if it is in the FLOWER), unless
     * it was still going down (a short press): then it goes back up.
     *
     * @return whether the maneuver drives the robot this loop (skip the manual intake then)
     */
    public boolean updateFlowerPickup(boolean blocked) {
        boolean a = gamepad.a && !gamepad.start;          // Start+A binds gamepad 1: never a pickup
        boolean pressed = a && !previousA;
        previousA = a;
        if (flowerPickup == null) {
            if (!pressed || blocked) return false;
            suspendManual();
            flowerPickup = new FlowerScoopManeuver(false);
            flowerClock.reset();
            robot.intake.intakeIn();
        }
        FlowerScoopManeuver.Leg leg = a && !blocked ? flowerPickup.update(flowerClock.seconds()) : null;
        if (leg == null) {
            // released while the pala was still going down: the robot has not moved, so raise it again
            if ("deploy".equals(flowerLeg)) robot.scoop.stow();
            flowerPickup = null;
            flowerLeg = "-";
            robot.drivetrain.stop();
            robot.intake.stop();
            start();
            return false;
        }
        if (leg.palaDown != robot.scoop.isDeployed()) {
            if (leg.palaDown) robot.scoop.deploy();
            else robot.scoop.stow();
        }
        robot.drivetrain.driveRobotCentric(leg.forward, 0.0, 0.0);
        flowerLeg = leg.name;
        return true;
    }

    /** The pickup's current leg, or "-" when it is not running. */
    public String flowerPickupLeg() {
        return flowerLeg;
    }

    public void updateIntake(boolean reverseRequested) {

        int requestedMode = reverseRequested ? -1
                : gamepad.left_trigger > 0.2 ? 1 : 0;

        if (requestedMode == intakeMode) {
            return;
        }

        if (intakeInCommand.isScheduled()) {
            intakeInCommand.cancel();
        }

        if (intakeOutCommand.isScheduled()) {
            intakeOutCommand.cancel();
        }

        intakeMode = requestedMode;

        if (intakeMode == 1) {
            intakeInCommand.schedule();
        } else if (intakeMode == -1) {
            intakeOutCommand.schedule();
        }
    }

    public void updateManualGate(boolean automatic, boolean cancel,
                                 boolean reverse) {
        if (automatic) {
            closeManualGate();
            return;
        }

        double target = robot.shooter.getTargetRPM();

        if (!gamepad.right_bumper || cancel || reverse || target <= 0.0) {
            closeManualGate();
            return;
        }

        if (manualGateRPM != target) {
            closeManualGate();

            if (robot.shooter.isAtTargetRPM()) {
                robot.gate.open();
                manualGateRPM = target;
            }
        }
    }

    private void closeManualGate() {
        if (manualGateRPM > 0.0) {
            robot.gate.close();
            manualGateRPM = 0.0;
        }
    }

    public void stop() {

        closeManualGate();
        updateIntakeStop();
        if (driveCommand.isScheduled()) {
            driveCommand.cancel();
        }

        if (resetYawCommand.isScheduled()) {
            resetYawCommand.cancel();
        }

        if (toggleScoopCommand.isScheduled()) {
            toggleScoopCommand.cancel();
        }
    }

    private void updateIntakeStop() {
        if (intakeInCommand.isScheduled()) {
            intakeInCommand.cancel();
        }

        if (intakeOutCommand.isScheduled()) {
            intakeOutCommand.cancel();
        }

        intakeMode = 0;
    }
}
