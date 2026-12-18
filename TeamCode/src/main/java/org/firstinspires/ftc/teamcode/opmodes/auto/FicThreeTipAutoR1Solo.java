package org.firstinspires.ftc.teamcode.opmodes.auto;

/** QUALIS route with two FLOWER pickups. Partner selection only chooses the PARK lane. */
public abstract class FicThreeTipAutoR1Solo extends FicThreeTipAuto {
    @Override
    protected String routeName() { return "R1 Solo"; }

    @Override
    protected void readSelection() {
        super.readSelection();
        mode = Mode.QUALIS;
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine("R1 Solo QUALIS: dpad up/down/left = partner TOP/BOTTOM/NO-SHOW for PARK; back = field");
        telemetry.addData("partner", partner.name());
        startTelemetry();
    }

    @Override
    protected void route() {
        segment("shoot 1");
        shootAt(true, 2.0);

        if (!inTime(beforeFlower(FLOWER_FAR), FLOWER_PULL_S, FLOWER_FAR, false)) return;
        segment("far flower");
        pull(FLOWER_FAR);
        // Back straight out of the base before turning toward the second CELL.
        drive(pose(beforeFlower(FLOWER_FAR)), 1.5);
        segment("shoot 2a");
        shootAt(false, 2.5);

        if (!inTime(beforeFlower(FLOWER_SIDE), FLOWER_PULL_S, FLOWER_SIDE, false)) return;
        segment("side flower");
        pull(FLOWER_SIDE);
        segment("shoot 2b");
        shootAt(false, 3.0);

        double[] gardenEnd = {GARDEN_PRE[0], GARDEN_STOP_Y_IN + 1.5, GARDEN_PRE[2]};
        if (!inTime(GARDEN_PRE, CREEP_S + DWELL_S, gardenEnd, true)) return;
        segment("garden");
        garden();
        segment("shoot 3");
        shootAt(true, 2.0);
    }
}
