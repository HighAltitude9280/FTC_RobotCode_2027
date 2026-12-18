package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic R1 Solo Blue", group = "Fic")
public class FicThreeTipAutoR1SoloBlue extends FicThreeTipAutoR1Solo {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
