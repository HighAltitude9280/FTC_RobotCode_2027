package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Fic Garden Park (Tupu, 19-dec): from Fic Pared's START, the GARDEN (straight pass and bumps, the corner ram among
 *  them), no volley, then PARK (BOTTOM by default). Start it EMPTY (no pre-loads): it holds 4. */
@Autonomous(name = "Fic Garden Park Blue", group = "Fic")
public class FicThreeTipAutoGardenParkBlue extends FicThreeTipAutoParedBlue {
    @Override
    protected String routeName() { return "Garden Park"; }

    @Override
    protected boolean lowBottomPark() { return true; }

    @Override
    protected void route() {
        gardenParkRoute();
    }
}
