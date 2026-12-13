package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs Blue", group = "Fic")
public class FicThreeTipAutoBlue extends FicThreeTipAuto {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
