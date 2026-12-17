package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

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

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(
                Servo.class, FicBotConstants.Gate.SERVO_NAME);

        PwmControl pwm = servo instanceof PwmControl
                ? (PwmControl) servo : null;

        if (pwm != null) pwm.setPwmDisable();

        RunLog log = RunLog.open(
                "FicGateTest", "event", "position", "pwm_on", "cycles");

        log.header("closed_position", FicBotConstants.Gate.CLOSED_POSITION)
           .header("open_position", FicBotConstants.Gate.OPEN_POSITION);

        double pos = Double.NaN;
        boolean lastX = false;
        boolean lastY = false;

        telemetry.addLine("TRIANGULO: ABRIR | CUADRADO: CERRAR");
        telemetry.addData("log", log.fileName());
        telemetry.update();

        try {
            waitForStart();

            while (opModeIsActive()) {

                boolean open = gamepad1.y && !lastY && !gamepad1.x;
                boolean close = gamepad1.x && !lastX && !gamepad1.y;

                if (open || close) {
                    pos = open
                            ? FicBotConstants.Gate.OPEN_POSITION
                            : FicBotConstants.Gate.CLOSED_POSITION;

                    pos = Math.max(0.0, Math.min(1.0, pos));

                    servo.setPosition(pos);
                    if (pwm != null) pwm.setPwmEnable();

                    log.row(open ? "open" : "close", pos, 1, 0);
                }

                lastX = gamepad1.x;
                lastY = gamepad1.y;

                telemetry.addData("OPEN", "%.3f",
                        FicBotConstants.Gate.OPEN_POSITION);
                telemetry.addData("CLOSED", "%.3f",
                        FicBotConstants.Gate.CLOSED_POSITION);
                telemetry.addData("COMANDO", "%.3f", pos);
                telemetry.addData("log", log.fileName());

                telemetry.update();
                idle();
            }
        } finally {
            if (pwm != null) pwm.setPwmDisable();
            log.close();
        }
    }
}
