package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Pre-loads from the wall, like {@link FicThreeTipAutoPared}'s first volley (same START, RPM and aim), then straight
 *  to PARK at the init-chosen end (default BOTTOM). Tupu, 19-dec. */
@Autonomous(name = "Fic Pared Preload Blue", group = "Fic")
public class FicThreeTipAutoParedPreloadBlue extends FicThreeTipAutoParedBlue {
    @Override
    protected void route() {
        segment("shoot 1");
        shootAt(true, 2.0);
        fromWall = false;
    }
}
