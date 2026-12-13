package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs R2 Red", group = "Fic")
public class FicThreeTipAutoR2Red extends FicThreeTipAutoR2 {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
