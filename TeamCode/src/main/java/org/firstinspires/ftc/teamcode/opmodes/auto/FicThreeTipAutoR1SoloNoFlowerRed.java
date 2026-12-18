package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Fic R1 Solo Red with the pala never lowered (event, 18-dec, Tupu: the pala is not reliable yet). Same route, shots,
 * FLOWER pulls and PARK as {@link FicThreeTipAutoR1SoloRed}; only usesScoop() is off, whatever Scoop.USE_IN_AUTO says
 * in Panels.
 */
@Autonomous(name = "Fic R1 Solo Red (No Flower)", group = "Fic")
public class FicThreeTipAutoR1SoloNoFlowerRed extends FicThreeTipAutoR1SoloRed {
    @Override
    protected boolean usesScoop() {
        return false;
    }
}
