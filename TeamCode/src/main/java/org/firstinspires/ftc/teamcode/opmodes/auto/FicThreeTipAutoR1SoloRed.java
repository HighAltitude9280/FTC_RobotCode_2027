package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic R1 Solo Red", group = "Fic")
public class FicThreeTipAutoR1SoloRed extends FicThreeTipAutoR1Solo {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
