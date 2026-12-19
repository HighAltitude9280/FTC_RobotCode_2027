package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic Pared Red", group = "Fic")
public class FicThreeTipAutoParedRed extends FicThreeTipAutoPared {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
