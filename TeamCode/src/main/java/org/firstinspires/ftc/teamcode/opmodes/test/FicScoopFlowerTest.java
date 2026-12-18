package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.fic.FlowerScoopManeuver;
import org.firstinspires.ftc.teamcode.constants.FicBotConstants.FlowerPickup;
import org.firstinspires.ftc.teamcode.robot.FicBotContainer;

/**
 * Fic Bot pala test at a FLOWER: place the robot square to the FLOWER, its front about
 * {@link FlowerPickup#START_GAP_M} away, and press A. The robot runs the intake and the pala pickup
 * ({@link FlowerScoopManeuver}, every value in Panels as {@link FlowerPickup}): pala down, approach, a slower contact leg
 * (if {@link FlowerPickup#CONTACT_ZONE_M} &gt; 0), push, optional unjam, back out, pala up, optional collect, tail.
 * Timed, open loop: the same sequence runs in the twin and on the robot.
 *
 * Gamepad 1 in init: dpad left = pala A (one servo), dpad right = pala B (two servos), dpad up/down = approach
 * power +-{@link #POWER_STEP} (writes {@link FlowerPickup#APPROACH_POWER}). After START: A = run once; X = unjam move
 * on/off; Y = collect move on/off (drive in again with the pala up after stowing); B = abort (stow, stop).
 */
@TeleOp(name = "Fic Scoop Flower Test", group = "Fic")
public class FicScoopFlowerTest extends LinearOpMode {
    public static final double POWER_STEP = 0.05;

    private boolean dual = false;

    @Override
    public void runOpMode() {
        // Init: pick the pala. dpad left = A (one servo), dpad right = B (two servos, needs "scoopRight" configured).
        boolean lastUp = false, lastDown = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) dual = false;
            if (gamepad1.dpad_right) dual = true;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (up && !lastUp) FlowerPickup.APPROACH_POWER = Math.min(1.0, FlowerPickup.APPROACH_POWER + POWER_STEP);
            if (down && !lastDown) FlowerPickup.APPROACH_POWER = Math.max(POWER_STEP, FlowerPickup.APPROACH_POWER - POWER_STEP);
            lastUp = up; lastDown = down;
            telemetry.addLine("Fic Scoop Flower Test: A run, X unjam on/off, B abort");
            telemetry.addData("pala (dpad left/right)", dual ? "B, two servos" : "A, one servo");
            telemetry.addData("approach power (dpad up/down)", "%.2f", FlowerPickup.APPROACH_POWER);
            telemetry.addData("maneuver s", "%.2f", FlowerScoopManeuver.seconds(dual));
            telemetry.update();
        }
        if (isStopRequested()) return;
        FicBotContainer robot = new FicBotContainer(hardwareMap, dual);
        ElapsedTime clock = new ElapsedTime();
        try {
            clock.reset();
            boolean lastA = false, lastX = false, lastY = false;
            int runs = 0;
            while (opModeIsActive()) {
                robot.periodic();
                boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;
                if (x && !lastX) FlowerPickup.UNJAM = !FlowerPickup.UNJAM;
                if (y && !lastY) FlowerPickup.COLLECT = !FlowerPickup.COLLECT;
                lastY = y;
                if (a && !lastA) runOnce(robot, clock, ++runs);
                lastA = a; lastX = x;
                show(clock, "idle", runs);
            }
        } finally {
            robot.stopAll();
        }
    }

    private void runOnce(FicBotContainer robot, ElapsedTime clock, int n) {
        FlowerScoopManeuver maneuver = new FlowerScoopManeuver(dual);
        ElapsedTime t = new ElapsedTime();
        robot.intake.intakeIn();
        boolean down = false;
        FlowerScoopManeuver.Leg leg;
        while (opModeIsActive() && (leg = maneuver.update(t.seconds())) != null) {
            if (gamepad1.b) break;
            if (leg.palaDown != down) {
                if (leg.palaDown) robot.scoop.deploy(); else robot.scoop.stow();
                down = leg.palaDown;
            }
            robot.drivetrain.driveRobotCentric(leg.forward, 0.0, 0.0);
            robot.periodic();
            show(clock, leg.name, n);
        }
        // done, aborted (B) or the OpMode ended: stop with the pala up
        robot.drivetrain.stop();
        robot.scoop.stow();
        robot.intake.stop();
    }

    private void show(ElapsedTime clock, String state, int runs) {
        telemetry.addData("state", state);
        telemetry.addData("t", "%.2f", clock.seconds());
        telemetry.addData("pala", dual ? "B" : "A");
        telemetry.addData("unjam", FlowerPickup.UNJAM ? "on" : "off");
        telemetry.addData("collect", FlowerPickup.COLLECT ? "on" : "off");
        telemetry.addData("approach power", "%.2f", FlowerPickup.APPROACH_POWER);
        telemetry.addData("contact", "%.2f m at %.2f", FlowerPickup.CONTACT_ZONE_M, FlowerPickup.CONTACT_POWER);
        telemetry.addData("runs", "%d", runs);
        telemetry.update();
    }
}
