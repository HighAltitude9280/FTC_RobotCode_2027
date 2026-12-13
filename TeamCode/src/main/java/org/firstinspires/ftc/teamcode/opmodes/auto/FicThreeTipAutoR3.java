package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Route R3: R2 plus a spare in passing. While it pulls the far FLOWER, the camera watches the second
 * CELL (TIP 2): if it is still up, the 4 POLLEN just pulled go there as the spare (1 s away) instead of the trip to the
 * first CELL and back (~7 s in R2's fallback). No stop of its own: a look stop at the first CELL after the GARDEN
 * cost ~1.2 s per run and left no time for TIP 3 (twin, 2 % of 3 TIPs in PLAYOFFS).
 * (A spare of loose POLLEN is not picked up: in the twin the HIVE's spill rests at x ~50-63 in, off every leg, and the
 * robot is full on the legs that pass nearest, measured in the sim.)
 */
public abstract class FicThreeTipAutoR3 extends FicThreeTipAuto {
    @Override
    protected String routeName() { return "R3"; }

    @Override
    protected void route() {
        step = "shoot 1";
        shoot(2.0);

        if (!worthGarden(BALLS_PER_VOLLEY * 4)) return;
        step = "garden";
        garden();
        step = "shoot 2a";
        shoot(3.5);

        step = "partner pre-loads";
        partnerPickup();
        step = "shoot 2b";
        leavePartnerPickup(2.5);
        shoot(2.0);

        if (!worthPull(FLOWER_FAR, BALLS_PER_VOLLEY * 2)) return;
        step = "far flower";
        watch(false);
        pull(FLOWER_FAR);
        step = "shoot 3a";
        spareIfStillUp(false);
        shoot(3.5);

        if (!worthPull(FLOWER_SIDE, BALLS_PER_VOLLEY)) return;
        step = "side flower";
        pull(FLOWER_SIDE);
        step = "shoot 3b";
        shoot(2.0);
    }
}
