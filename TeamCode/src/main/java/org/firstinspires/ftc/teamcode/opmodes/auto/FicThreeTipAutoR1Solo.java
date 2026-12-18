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

        if (!inTime(beforeFlower(FLOWER_SIDE), pullSeconds(), FLOWER_SIDE, false)) return;
        segment("side flower");
        pull(FLOWER_SIDE);
        segment("shoot 2a");
        shoot(2.5);   // with the look's fallback: the first CELL still up (TIP 1 short) gets what it lacks

        if (!inTime(beforeFlower(FLOWER_FAR), pullSeconds(), FLOWER_FAR, false)) return;
        segment("far flower");
        pull(FLOWER_FAR);
        // Back straight out of the base before turning toward the second CELL (with the pala too: its collect leg ends
        // close to the base again).
        drive(pose(beforeFlower(FLOWER_FAR)), 1.5);
        segment("shoot 2b");
        shoot(3.0);
    }
}
