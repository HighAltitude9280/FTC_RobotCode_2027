package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs R1 Red", group = "Fic")
public class FicThreeTipAutoR1Red extends FicThreeTipAutoR1 {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
