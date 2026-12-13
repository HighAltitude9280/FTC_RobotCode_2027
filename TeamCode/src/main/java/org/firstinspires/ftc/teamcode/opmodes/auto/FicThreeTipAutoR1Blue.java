package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs R1 Blue", group = "Fic")
public class FicThreeTipAutoR1Blue extends FicThreeTipAutoR1 {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
