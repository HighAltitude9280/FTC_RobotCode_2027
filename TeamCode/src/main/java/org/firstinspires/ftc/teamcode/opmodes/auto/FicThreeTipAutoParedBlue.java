package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic Pared Blue", group = "Fic")
public class FicThreeTipAutoParedBlue extends FicThreeTipAutoPared {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
