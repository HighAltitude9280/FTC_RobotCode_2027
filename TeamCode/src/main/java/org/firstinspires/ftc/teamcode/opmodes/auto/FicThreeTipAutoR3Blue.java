package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic 3 TIPs R3 Blue", group = "Fic")
public class FicThreeTipAutoR3Blue extends FicThreeTipAutoR3 {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
