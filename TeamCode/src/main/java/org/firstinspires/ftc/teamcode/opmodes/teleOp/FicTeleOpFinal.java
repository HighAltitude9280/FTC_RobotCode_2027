package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.robot.FicHeadingHandoff;

/**
 * Fic Bot TeleOp for the event (Tupu, 18-dec), with plain controls and no automation.
 *
 * <p>Driver (gamepad 1):
 * <ul>
 *   <li>Sticks: field-centric drive (left = move, right X = turn).</li>
 *   <li>RT held: shoot. The flywheel goes to {@link #SHOOT_RPM}; once it is on speed the gate opens and the intake
 *       feeds at {@link #SHOOT_INTAKE_POWER}. The gate stays open while RT is held. Releasing RT closes the gate,
 *       stops the flywheel and gives the intake back to the operator.</li>
 *   <li>RB held: precision mode (drive scaled by {@link #PRECISION_SCALE}).</li>
 *   <li>Options: reset the field-centric heading (forward = where the robot faces now).</li>
 * </ul>
 *
 * <p>Operator (gamepad 2):
 * <ul>
 *   <li>LB: scoop down. RB: scoop up.</li>
 *   <li>Cross (A): intake on. Triangle (Y): outtake on. Both stay on until another of these presses.</li>
 *   <li>Square (X): everything off except the drive (intake and flywheel to 0 power, gate closed). Any button turns
 *       its subsystem back on.</li>
 *   <li>Circle (B): toggle the gate (ignored while the driver holds RT).</li>
 * </ul>
 */
@Configurable   // Panels: SHOOT_RPM, SHOOT_INTAKE_POWER, INTAKE_POWER, OUTTAKE_POWER, PRECISION_SCALE
@TeleOp(name = "Fic TeleOp Final (Dios Plan)", group = "Fic")
public class FicTeleOpFinal extends LinearOpMode {
    public static double SHOOT_RPM = 2160.0;
    public static double SHOOT_INTAKE_POWER = 0.8;
    public static double INTAKE_POWER = FicBotConstants.IntakeIndexer.IN_POWER;
    public static double OUTTAKE_POWER = FicBotConstants.IntakeIndexer.OUT_POWER;
    public static double PRECISION_SCALE = 0.4;
    public static double TRIGGER_THRESHOLD = 0.2;

    private enum IntakeMode { OFF, IN, OUT }

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);

        // Same frame as FicTeleOp: after a recent AUTO, forward = away from our drivers' wall.
        double offset = FicHeadingHandoff.takeOffset();
        String headingFrom = "INIT (Options re-centres)";
        if (!Double.isNaN(offset)) {
            robot.drivetrain.setFieldOffsetRadians(offset);
            headingFrom = String.format("AUTO %s (%.0f deg)", FicHeadingHandoff.savedBlue() ? "BLUE" : "RED",
                    Math.toDegrees(offset));
        }
        boolean frameBlue = FicHeadingHandoff.savedBlue();

        telemetry.addLine("Fic TeleOp Final (Dios Plan)");
        telemetry.addData("heading from", headingFrom);
        telemetry.update();

        IntakeMode intakeMode = IntakeMode.OFF;
        boolean shooting = false, gateOpenedForShot = false;
        boolean lastOptions = false, lastLb2 = false, lastRb2 = false, lastUp2 = false, lastDown2 = false,
                lastLeft2 = false, lastRight2 = false;

        try {
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                robot.periodic();
                FicHeadingHandoff.saveDriverFrame(robot.drivetrain.getFieldHeadingRadians(), frameBlue);

                // ---- Driver: drive
                boolean options = gamepad1.options;
                if (options && !lastOptions) robot.drivetrain.resetYaw();
                lastOptions = options;

                double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                robot.drivetrain.driveFieldCentric(
                        -gamepad1.left_stick_y * scale,
                        gamepad1.left_stick_x * scale,
                        gamepad1.right_stick_x * scale);

                // ---- Operator: scoop, intake mode, kill, gate toggle (edges)
                // Face buttons, same places as the dpad had (18-dec, Tupu): cross = down, triangle = up,
                // square = left, circle = right (a/y/x/b on the SDK's names).
                boolean lb2 = gamepad2.left_bumper, rb2 = gamepad2.right_bumper, up2 = gamepad2.y,
                        down2 = gamepad2.a, left2 = gamepad2.x, right2 = gamepad2.b;
                if (lb2 && !lastLb2) robot.scoop.deploy();
                if (rb2 && !lastRb2) robot.scoop.stow();
                if (down2 && !lastDown2) intakeMode = IntakeMode.IN;
                if (up2 && !lastUp2) intakeMode = IntakeMode.OUT;
                boolean shootHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD;
                if (left2 && !lastLeft2) {
                    intakeMode = IntakeMode.OFF;
                    robot.intake.setPower(0.0);
                    robot.shooter.stop();
                    robot.gate.close();
                }
                if (right2 && !lastRight2 && !shootHeld) robot.gate.toggle();
                lastLb2 = lb2; lastRb2 = rb2; lastUp2 = up2; lastDown2 = down2; lastLeft2 = left2;
                lastRight2 = right2;

                // ---- Driver: shoot
                if (shootHeld) {
                    if (!shooting) {
                        robot.gate.close();                 // nothing reaches the flywheel while it spins up
                        gateOpenedForShot = false;
                    }
                    robot.shooter.setTargetRPM(SHOOT_RPM);
                    if (!gateOpenedForShot && robot.shooter.isAtTargetRPM()) {
                        robot.gate.open();
                        gateOpenedForShot = true;
                    }
                } else if (shooting) {
                    robot.gate.close();
                    robot.shooter.stop();
                    gateOpenedForShot = false;
                }
                shooting = shootHeld;

                // ---- Intake: the shot feeds once the gate is open; otherwise the operator's mode
                double intakePower;
                if (shooting && gateOpenedForShot) intakePower = SHOOT_INTAKE_POWER;
                else if (intakeMode == IntakeMode.IN) intakePower = INTAKE_POWER;
                else if (intakeMode == IntakeMode.OUT) intakePower = OUTTAKE_POWER;
                else intakePower = 0.0;
                robot.intake.setPower(intakePower);

                telemetry.addData("shoot", !shooting ? "-" : gateOpenedForShot ? "FIRING" : "SPIN-UP");
                telemetry.addData("rpm", "%.0f / %.0f", robot.shooter.getCurrentRPM(), robot.shooter.getTargetRPM());
                telemetry.addData("gate", robot.gate.isOpen() ? "OPEN" : "closed");
                telemetry.addData("intake", "%s %.2f", intakeMode, intakePower);
                telemetry.addData("scoop", robot.scoop.isDeployed() ? "DOWN" : "up");
                telemetry.addData("precision", gamepad1.right_bumper);
                telemetry.addData("heading", "%.1f", robot.drivetrain.getHeadingDegrees());
                telemetry.addData("heading from", headingFrom);
                telemetry.update();
            }
        } finally {
            robot.stopAll();
        }
    }
}
