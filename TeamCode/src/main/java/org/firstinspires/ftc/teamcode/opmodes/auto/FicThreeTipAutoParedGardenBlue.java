package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Pre-loads from the wall (same START, RPM and aim as {@link FicThreeTipAutoPared}), the GARDEN, then a volley from
 *  the wall at the CELL that is up, then PARK at the init-chosen end (default BOTTOM). No pala. Tupu, 19-dec. */
@Autonomous(name = "Fic Pared Garden Blue", group = "Fic")
public class FicThreeTipAutoParedGardenBlue extends FicThreeTipAutoParedBlue {
    @Override
    protected boolean lowBottomPark() { return true; }

    @Override
    protected void route() {
        gardenRoute();
    }
}
