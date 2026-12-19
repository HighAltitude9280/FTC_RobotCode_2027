package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** {@link FicThreeTipAutoParedRed} with the pala never lowered (the FLOWERs only by the intake's press). */
@Autonomous(name = "Fic Pared Red (No Flower)", group = "Fic")
public class FicThreeTipAutoParedNoFlowerRed extends FicThreeTipAutoParedRed {
    @Override
    protected boolean usesScoop() {
        return false;
    }
}
