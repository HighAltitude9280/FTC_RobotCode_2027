package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs Red", group = "Fic")
public class FicThreeTipAutoRed extends FicThreeTipAuto {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
