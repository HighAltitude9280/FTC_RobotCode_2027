package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Fic Preload Blue", group = "Fic")
public class FicPreloadAutoBlue extends FicPreloadAuto {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
