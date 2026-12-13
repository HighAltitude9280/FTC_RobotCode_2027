package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs R3 Red", group = "Fic")
public class FicThreeTipAutoR3Red extends FicThreeTipAutoR3 {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
