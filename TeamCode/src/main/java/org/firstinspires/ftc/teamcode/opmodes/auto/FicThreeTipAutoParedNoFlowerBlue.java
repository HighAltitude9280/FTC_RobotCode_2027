package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** {@link FicThreeTipAutoParedBlue} with the pala never lowered (the FLOWERs only by the intake's press). */
@Autonomous(name = "Fic Pared Blue (No Flower)", group = "Fic")
public class FicThreeTipAutoParedNoFlowerBlue extends FicThreeTipAutoParedBlue {
    @Override
    protected boolean usesScoop() {
        return false;
    }
}
