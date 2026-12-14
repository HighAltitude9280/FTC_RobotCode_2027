package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "FicTeleOpBlue", group = "Fic")
public class FicTeleOpBlue extends FicTeleOp {
    @Override
    protected boolean isBlueAlliance() {
        return true;
    }
}
