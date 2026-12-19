package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** {@link FicThreeTipAutoFondo}: far-wall START, wait, PRELOAD at the second CELL, PARK TOP. Tupu, 19-dec. */
@Autonomous(name = "Fic Fondo Red", group = "Fic")
public class FicThreeTipAutoFondoRed extends FicThreeTipAutoFondo {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
