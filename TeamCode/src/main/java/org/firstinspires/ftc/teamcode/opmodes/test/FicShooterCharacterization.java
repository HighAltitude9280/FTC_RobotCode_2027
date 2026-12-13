package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

@TeleOp(name = "Fic Shooter Characterization", group = "Fic")
public class FicShooterCharacterization extends LinearOpMode {

    private static final double[] RPM_LEVELS = {
        2400.0, 2800.0, 3200.0
    };

    private static final double READY_SECONDS = 0.3;
    private static final double MAX_FEED_SECONDS = 1.5;

    @Override
    public void runOpMode() {

        FicBotContainer robot = new FicBotContainer(hardwareMap);

        VoltageSensor battery =
                hardwareMap.voltageSensor.iterator().next();

        int level = 0;

        boolean previousUp = false;
        boolean previousDown = false;
        boolean previousRB = false;

        boolean inhibited = true;
        boolean feeding = false;
        boolean measuring = false;
        boolean speedDropped = false;

        double readySince = -1.0;
        double feedStart = 0.0;

        double beforeRPM = 0.0;
        double minimumRPM = 0.0;
        double minimumTime = 0.0;
        double recoverySeconds = -1.0;

        int feedCount = 0;

        telemetry.addData("init", "ok");
        telemetry.addLine("Dpad: RPM | Hold A: spin up");
        telemetry.addLine("Hold RB when ready: feed | B: cancel");
        telemetry.update();

        try {

            waitForStart();

            while (opModeIsActive()) {

                double now = getRuntime();

                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;
                boolean rb = gamepad1.right_bumper;

                // Change RPM only while the shooter is disabled.
                if (!gamepad1.a && !gamepad1.b) {

                    if (up && !previousUp && !down) {
                        level = Math.min(
                                RPM_LEVELS.length - 1, level + 1);
                    }

                    if (down && !previousDown && !up) {
                        level = Math.max(0, level - 1);
                    }
                }

                // Cancel requires releasing A before restarting.
                if (gamepad1.b) {
                    inhibited = true;
                } else if (!gamepad1.a) {
                    inhibited = false;
                }

                boolean enabled =
                        gamepad1.a && !inhibited && !gamepad1.b;

                double selectedRPM = RPM_LEVELS[level];

                if (enabled) {
                    robot.shooter.setTargetRPM(selectedRPM);
                } else {
                    robot.shooter.stop();
                }

                robot.periodic();

                double rpm = robot.shooter.getCurrentRPM();

                boolean inTolerance =
                        enabled && robot.shooter.isAtTargetRPM();

                if (inTolerance) {
                    if (readySince < 0.0) {
                        readySince = now;
                    }
                } else {
                    readySince = -1.0;
                }

                boolean ready = readySince >= 0.0
                        && now - readySince >= READY_SECONDS;

                // Require a fresh RB press after reaching speed.
                if (enabled && ready && rb && !previousRB) {

                    feeding = true;
                    measuring = true;
                    speedDropped = false;

                    feedStart = now;

                    beforeRPM = rpm;
                    minimumRPM = rpm;
                    minimumTime = now;
                    recoverySeconds = -1.0;

                    feedCount++;
                }

                if (!enabled || !rb
                        || now - feedStart >= MAX_FEED_SECONDS) {
                    feeding = false;
                }

                if (feeding) {
                    robot.gate.open();
                    robot.intake.intakeIn();
                } else {
                    robot.gate.close();
                    robot.intake.stop();
                }

                // Measure the RPM drop and recovery.
                if (measuring && enabled) {

                    if (rpm < minimumRPM) {
                        minimumRPM = rpm;
                        minimumTime = now;
                    }

                    if (rpm < selectedRPM - 50.0) {
                        speedDropped = true;
                    }

                    if (speedDropped && inTolerance && !feeding) {
                        recoverySeconds = now - minimumTime;
                        measuring = false;
                    }
                }

                if (!enabled) {
                    measuring = false;
                }

                telemetry.addData("selected_rpm", selectedRPM);
                telemetry.addData("target_rpm",
                        robot.shooter.getTargetRPM());

                telemetry.addData("actual_rpm", "%.1f", rpm);

                telemetry.addData("error_rpm", "%.1f",
                        robot.shooter.getTargetRPM() - rpm);

                telemetry.addData("ready", ready);
                telemetry.addData("feeding", feeding);
                telemetry.addData("gate", robot.gate.isOpen());

                telemetry.addData("feed_count", feedCount);
                telemetry.addData("before_rpm", "%.1f", beforeRPM);
                telemetry.addData("minimum_rpm", "%.1f", minimumRPM);

                telemetry.addData("rpm_drop", "%.1f",
                        beforeRPM - minimumRPM);

                telemetry.addData("recovery_s", "%.3f",
                        recoverySeconds);

                telemetry.addData("battery_v", "%.2f",
                        battery.getVoltage());

                telemetry.update();

                previousUp = up;
                previousDown = down;
                previousRB = rb;
            }

        } finally {

            robot.stopAll();

            // Apply the zero target to the software velocity loop.
            robot.shooter.periodic();
        }
    }
}
