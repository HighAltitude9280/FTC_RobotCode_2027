package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** {@link FicThreeTipAutoParedSpare}, Red (twin study; disabled on the Driver Station). */
@Disabled
@Autonomous(name = "Fic Pared Spare Red", group = "Fic")
public class FicThreeTipAutoParedSpareRed extends FicThreeTipAutoParedSpare {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
