package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** {@link FicThreeTipAutoParedSpare}, Blue (twin study; disabled on the Driver Station). */
@Disabled
@Autonomous(name = "Fic Pared Spare Blue", group = "Fic")
public class FicThreeTipAutoParedSpareBlue extends FicThreeTipAutoParedSpare {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
