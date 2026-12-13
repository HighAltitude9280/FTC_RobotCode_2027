package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Route R2: GARDEN + partner to the second CELL, far + side FLOWER to the first, with our shot poses, then PARK.
 *  TIP 1: the pre-load into the first CELL.
 *  TIP 2: the GARDEN, then the partner's pre-loads, into the second CELL.
 *  TIP 3: the far FLOWER, then the side FLOWER, into the first CELL (up again after TIP 2); the last volley is from
 *         SHOOT_FIRST, next to the side FLOWER.
 * Every volley goes to the CELL that is up (base fallback). A pickup is skipped when it does not fit (QUALIS: with
 * PARK after it) or no TIP is reachable with the balls still to come.
 */
public abstract class FicThreeTipAutoR2 extends FicThreeTipAuto {
    @Override
    protected String routeName() { return "R2"; }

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
        pull(FLOWER_FAR);
        step = "shoot 3a";
        shoot(3.5);

        if (!worthPull(FLOWER_SIDE, BALLS_PER_VOLLEY)) return;
        step = "side flower";
        pull(FLOWER_SIDE);
        step = "shoot 3b";
        shoot(2.0);
    }
}
