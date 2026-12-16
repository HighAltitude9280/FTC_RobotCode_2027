package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Gate servo check. A servo reports no position: {@link Servo#getPosition()} only returns the last command, so the
 * telemetry cannot say whether the gate moved. This test drives the servo step by step and in cycles while someone
 * watches the gate (or films it), to find where it fails: a position it cannot reach, binding, a hard stop it pushes
 * against (it buzzes and heats up), or a servo in continuous mode.
 *
 * <p>Gamepad 1: dpad up/down = position +-0.05, dpad right/left = +-0.01; A = closed ({@code Gate.CLOSED_POSITION}),
 * B = open ({@code Gate.OPEN_POSITION}), both live in Panels; X = cycle closed/open every {@link #DWELL_S} (again to
 * stop); Y = PWM off/on (off: the servo goes limp; if the gate then moves by itself, something pushes on it).
 */
@Configurable   // Panels: DWELL_S
@TeleOp(name = "Fic Gate Test", group = "Fic")
public class FicGateTest extends LinearOpMode {
    public static double DWELL_S = 0.6;
    /** 0..1 spans 270 deg with the hub's default 600-2400 us pulses [inferido]. */
    public static final double DEG_PER_UNIT = 270.0;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, FicBotConstants.Gate.SERVO_NAME);
        PwmControl pwm = servo instanceof PwmControl ? (PwmControl) servo : null;
        RunLog log = RunLog.open("FicGateTest", "event", "position", "pwm_on", "cycles");
        log.header("closed_position", FicBotConstants.Gate.CLOSED_POSITION)
                .header("open_position", FicBotConstants.Gate.OPEN_POSITION)
                .header("pwm_range_us", pwm == null ? "n/a" : pwm.getPwmRange().usPulseLower + "-" + pwm.getPwmRange().usPulseUpper);
        telemetry.addLine("Fic Gate Test: mira la compuerta, la telemetria solo dice lo que se ordeno");
        telemetry.addData("log", log.fileName());
        telemetry.update();
        waitForStart();

        double pos = FicBotConstants.Gate.CLOSED_POSITION;
        servo.setPosition(pos);
        boolean cycling = false, pwmOn = true, openNext = true;
        int cycles = 0;
        ElapsedTime cycleClock = new ElapsedTime();
        boolean lUp = false, lDown = false, lLeft = false, lRight = false, lA = false, lB = false, lX = false, lY = false;
        try {
            while (opModeIsActive()) {
                String event = "";
                double before = pos;
                if (gamepad1.dpad_up && !lUp) pos += 0.05;
                if (gamepad1.dpad_down && !lDown) pos -= 0.05;
                if (gamepad1.dpad_right && !lRight) pos += 0.01;
                if (gamepad1.dpad_left && !lLeft) pos -= 0.01;
                if (gamepad1.a && !lA) { pos = FicBotConstants.Gate.CLOSED_POSITION; cycling = false; }
                if (gamepad1.b && !lB) { pos = FicBotConstants.Gate.OPEN_POSITION; cycling = false; }
                if (gamepad1.x && !lX) { cycling = !cycling; cycleClock.reset(); event = cycling ? "cycle_on" : "cycle_off"; }
                if (gamepad1.y && !lY) {
                    pwmOn = !pwmOn;
                    if (pwm != null) { if (pwmOn) pwm.setPwmEnable(); else pwm.setPwmDisable(); }
                    event = pwmOn ? "pwm_on" : "pwm_off";
                }
                lUp = gamepad1.dpad_up; lDown = gamepad1.dpad_down; lLeft = gamepad1.dpad_left; lRight = gamepad1.dpad_right;
                lA = gamepad1.a; lB = gamepad1.b; lX = gamepad1.x; lY = gamepad1.y;

                if (cycling && cycleClock.seconds() >= DWELL_S) {
                    cycleClock.reset();
                    pos = openNext ? FicBotConstants.Gate.OPEN_POSITION : FicBotConstants.Gate.CLOSED_POSITION;
                    if (!openNext) cycles++;
                    openNext = !openNext;
                }
                pos = Math.max(0.0, Math.min(1.0, pos));
                if (pos != before) {
                    servo.setPosition(pos);
                    if (event.isEmpty()) event = "set";
                }
                log.row(event, pos, pwmOn ? 1 : 0, cycles);

                telemetry.addData("ordenada", "%.2f  (~%.0f deg) [no es medida]", pos, pos * DEG_PER_UNIT);
                telemetry.addData("cerrada / abierta", "%.2f / %.2f  (A / B, Panels)", FicBotConstants.Gate.CLOSED_POSITION,
                        FicBotConstants.Gate.OPEN_POSITION);
                telemetry.addData("ciclos", "%d %s (X)", cycles, cycling ? "corriendo" : "parado");
                telemetry.addData("PWM", pwm == null ? "sin PwmControl" : pwmOn ? "prendido (Y apaga)" : "APAGADO: servo suelto");
                telemetry.addData("rango PWM", pwm == null ? "n/a" : String.format("%.0f-%.0f us",
                        pwm.getPwmRange().usPulseLower, pwm.getPwmRange().usPulseUpper));
                telemetry.addData("log", log.error() == null ? log.fileName() : "OFF: " + log.error());
                telemetry.update();
            }
        } finally {
            log.close();
        }
    }
}
