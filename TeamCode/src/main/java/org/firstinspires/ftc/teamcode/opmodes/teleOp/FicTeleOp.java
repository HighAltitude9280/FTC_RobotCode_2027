package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import com.pedropathing.ivy.Scheduler;
import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.controllerProfiles.FicDriverProfile;
import org.firstinspires.ftc.teamcode.controllerProfiles.FicOperatorProfile;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.robot.FicHeadingHandoff;

@TeleOp(name = "FicTeleOp", group = "Fic")
public class FicTeleOp extends LinearOpMode {

    protected boolean isBlueAlliance() {
        return false;
    }

    @Override
    public void runOpMode() {

        Scheduler.reset();

        FicBotContainer robot = new FicBotContainer(hardwareMap);

        FicDriverProfile driver =
                new FicDriverProfile(gamepad1, robot);

        FicOperatorProfile operator =
                new FicOperatorProfile(gamepad2, robot);

        FicAutoShoot autoShoot =
                new FicAutoShoot(robot, isBlueAlliance());

        boolean autoActive = false;
        boolean autoBlocked = false;

        // Field-centric "forward" = away from our drivers' wall, from the AUTO's last heading (the IMU was just zeroed
        // at that same heading). Without a recent AUTO it stays "where the robot faces now"; Options re-centres.
        // The saved alliance wins: the drivers stand where they stood in the AUTO, whichever TeleOp was picked.
        boolean frameBlue = FicHeadingHandoff.fresh() ? FicHeadingHandoff.savedBlue() : isBlueAlliance();
        double offset = FicHeadingHandoff.takeOffset();
        String headingFrom = "INIT (forward = where the robot faces; Options re-centres)";
        if (!Double.isNaN(offset)) {
            robot.drivetrain.setFieldOffsetRadians(offset);
            headingFrom = String.format("AUTO %s (%.0f deg from forward)", frameBlue ? "BLUE" : "RED",
                    Math.toDegrees(offset));
            if (frameBlue != isBlueAlliance()) headingFrom += " - WRONG TELEOP: this one is "
                    + (isBlueAlliance() ? "BLUE" : "RED");
        }

        try {
            telemetry.addData("alliance",
                    isBlueAlliance() ? "BLUE" : "RED");
            telemetry.addData("heading from", headingFrom);
            telemetry.addData("init", "ok");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            driver.start();

            while (opModeIsActive()) {

                robot.periodic();
                // a re-INIT of this TeleOp keeps the drivers' frame
                FicHeadingHandoff.saveDriverFrame(robot.drivetrain.getFieldHeadingRadians(), frameBlue);

                boolean held = driver.isAutoShootRequested();
                boolean cancel = operator.isAutoCancelRequested();
                boolean reverse = operator.isReverseRequested();

                // Require a fresh trigger press after a manual override.
                if (!held) {
                    autoBlocked = false;
                } else if (cancel || reverse
                        || driver.isGateOverrideRequested()) {
                    autoBlocked = true;
                }

                boolean automatic = held && !autoBlocked;

                // Driver A: the pala pickup at a FLOWER; AutoShoot, cancel and reverse stop it.
                boolean flower = driver.updateFlowerPickup(automatic || cancel || reverse);

                if (automatic && !autoActive) {
                    driver.suspendManual();
                }

                if (!automatic) {
                    autoShoot.update(false);

                    if (autoActive) {
                        // Return CANCELLED to IDLE before the next press.
                        autoShoot.update(false);
                        driver.start();
                    }
                }

                driver.update(automatic);
                operator.update(automatic);

                if (!automatic && !flower) {
                    driver.updateIntake(reverse);
                }

                Scheduler.execute();

                if (automatic) {
                    // The operator's CELL choice and fudge scale (Tupu's FicOperatorProfile) go to AutoShoot.
                    FicOperatorProfile.CellOverride c = operator.getCellOverride();
                    autoShoot.setCellOverride(c == FicOperatorProfile.CellOverride.A ? FicAutoShoot.Cell.A
                            : c == FicOperatorProfile.CellOverride.B ? FicAutoShoot.Cell.B : FicAutoShoot.Cell.AUTO);
                    autoShoot.setFudgeScale(operator.getFudgeScale());
                    autoShoot.update(true);
                } else if (cancel) {
                    robot.shooter.stop();
                }

                driver.updateManualGate(automatic, cancel, reverse);

                autoActive = automatic;

                telemetry.addData("flower_pickup", driver.flowerPickupLeg());
                telemetry.addData("heading from", headingFrom);
                telemetry.addData("auto_shoot", autoShoot.state());
                telemetry.addData("auto_cell", autoShoot.targetCell());
                telemetry.addData("auto_error", autoShoot.lastErrDeg());
                telemetry.addData("auto_blocked", autoBlocked);
                telemetry.addData("auto_rpm", autoShoot.lastRpm());
                telemetry.addData("auto_dist", autoShoot.lastDistanceM());

                telemetry.addData("cell_override",
                        operator.getCellOverride());

                telemetry.addData("fudge_scale",
                        operator.getFudgeScale());


                telemetry.addData("shooter_rpm",
                        robot.shooter.getCurrentRPM());

                telemetry.addData("shooter_target",
                        robot.shooter.getTargetRPM());

                telemetry.addData("gate_open", robot.gate.isOpen());

                telemetry.addData("shooter_ready",
                        robot.shooter.isAtTargetRPM());

                telemetry.addData("heading",
                        robot.drivetrain.getHeadingDegrees());

                telemetry.addData("scoop",
                        robot.scoop.isDeployed());

                telemetry.update();
            }

        } finally {
            autoShoot.update(false);
            driver.stop();
            operator.stop();
            robot.stopAll();
            Scheduler.reset();
        }
    }
}
