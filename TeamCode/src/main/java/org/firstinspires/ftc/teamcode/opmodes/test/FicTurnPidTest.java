package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.FicImuLocalizer;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;
import org.firstinspires.ftc.teamcode.util.FicHeadingPid;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Arrays;
import java.util.Locale;

/**
 * Tunes the LT's heading PD (FicHeadingPid, gains in Panels) on the robot (Tupu, 19-dec). Each D-pad press asks for a
 * step from the current target: up +45, down -45, right +15, left -15 degrees (Y: +90). The robot holds the target;
 * telemetry shows the error, how long the last step took to settle within FicHeadingPid.TOL_DEG and its overshoot.
 * Goal: a 45-degree step settles in 0.8 s or less with 3 degrees or less of overshoot. Left stick drives (field
 * centric) to try it while moving. Also shows the Limelight's tags and the driver-frame heading, to measure
 * FicTeleOpFinal's DRIVER_AIM_DEG_RED/BLUE: aim the robot by hand (B frees the turn), read "driver heading".
 * Every loop goes to FicTurnPidTest.csv.
 */
@Configurable
@TeleOp(name = "Fic Turn PID Test", group = "Fic")
public class FicTurnPidTest extends LinearOpMode {
    public static double STEP_SMALL_DEG = 15.0, STEP_DEG = 45.0, STEP_BIG_DEG = 90.0;

    @Override
    public void runOpMode() {
        FicBotContainer robot = new FicBotContainer(hardwareMap);
        FicImuLocalizer odometry = new FicImuLocalizer(hardwareMap);
        odometry.reset();
        FicHeadingPid pid = new FicHeadingPid();
        RunLog log = RunLog.open("FicTurnPidTest", "target_deg", "heading_deg", "error_deg", "omega_dps", "turn",
                "kp", "kd", "min", "max");
        telemetry.addLine("D-pad: up +45 / down -45 / right +15 / left -15, Y +90 | B held: turn free | gains in Panels");
        telemetry.update();
        try {
            waitForStart();
            ElapsedTime clock = new ElapsedTime();
            double target = Double.NaN, stepAt = -1, stepSize = 0, settleS = Double.NaN, overshoot = 0, worst = 0;
            boolean[] held = new boolean[5];
            while (opModeIsActive()) {
                robot.periodic();
                odometry.update();
                double now = clock.seconds();
                double h = odometry.pose().heading();
                if (Double.isNaN(target)) target = h;
                boolean[] down = {gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.y};
                double[] steps = {STEP_DEG, -STEP_DEG, STEP_SMALL_DEG, -STEP_SMALL_DEG, STEP_BIG_DEG};
                for (int i = 0; i < down.length; i++) {
                    if (down[i] && !held[i]) {
                        target += Math.toRadians(steps[i]);
                        stepAt = now;
                        stepSize = steps[i];
                        settleS = Double.NaN;
                        overshoot = worst = 0;
                    }
                    held[i] = down[i];
                }
                double omega = odometry.velocity().omega;
                double turn = pid.update(target, h, omega);
                double err = pid.lastErrorDeg();
                if (stepAt >= 0) {
                    double past = -Math.signum(stepSize) * err;       // > 0: past the target
                    overshoot = Math.max(overshoot, past);
                    if (Math.abs(err) <= FicHeadingPid.TOL_DEG) { if (Double.isNaN(settleS)) settleS = now - stepAt; }
                    else if (!Double.isNaN(settleS)) worst = Math.max(worst, Math.abs(err));   // left the band again
                }
                if (gamepad1.b) { turn = gamepad1.right_stick_x; target = h; }
                robot.drivetrain.driveFieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, turn);
                log.row(f(Math.toDegrees(target)), f(Math.toDegrees(h)), f(err), f(Math.toDegrees(omega)), f(turn),
                        FicHeadingPid.KP, FicHeadingPid.KD, FicHeadingPid.MIN_POWER, FicHeadingPid.MAX_POWER);

                telemetry.addData("target / heading", "%.1f / %.1f deg", Math.toDegrees(target), Math.toDegrees(h));
                telemetry.addData("error", "%.2f deg", err);
                telemetry.addData("last step", "%+.0f deg: settled in %s, overshoot %.1f deg%s", stepSize,
                        Double.isNaN(settleS) ? "-" : String.format(Locale.US, "%.2f s", settleS), overshoot,
                        worst > 0 ? String.format(Locale.US, ", left band by %.1f", worst) : "");
                telemetry.addData("goal", "45 deg in <= 0.8 s, overshoot <= 3 deg");
                telemetry.addData("gains", "kP %.2f kD %.3f min %.2f max %.2f tol %.1f", FicHeadingPid.KP,
                        FicHeadingPid.KD, FicHeadingPid.MIN_POWER, FicHeadingPid.MAX_POWER, FicHeadingPid.TOL_DEG);
                telemetry.addData("turn", "%.2f", turn);
                telemetry.addData("driver heading", "%.1f deg", Math.toDegrees(robot.drivetrain.getFieldHeadingRadians()));
                telemetry.addData("ll", "%s tags %s", robot.limelight.isConnected() ? "on" : "OFF",
                        Arrays.toString(robot.limelight.visibleTagIds()));
                telemetry.update();
            }
        } finally {
            log.close();
            robot.drivetrain.driveRobotCentric(0, 0, 0);
        }
    }

    private static String f(double v) {
        return String.format(Locale.US, "%.2f", v);
    }
}
