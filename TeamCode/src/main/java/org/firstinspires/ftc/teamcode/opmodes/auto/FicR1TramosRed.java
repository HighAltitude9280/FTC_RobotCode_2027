package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic R1 Tramos Red", group = "Fic")
public class FicR1TramosRed extends FicR1Tramos {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
