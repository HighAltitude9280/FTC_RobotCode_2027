package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic Preload Red", group = "Fic")
public class FicPreloadAutoRed extends FicPreloadAuto {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
