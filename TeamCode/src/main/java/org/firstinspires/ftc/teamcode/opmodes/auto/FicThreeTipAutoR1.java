package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Route R1: the first 3-TIP order, then PARK.
 *  TIP 1: the pre-load into the first CELL.
 *  TIP 2: the partner's pre-loads, then the far FLOWER, into the second CELL.
 *  TIP 3: the side FLOWER, then the GARDEN, into the first CELL (up again after TIP 2).
 * Every volley goes to the CELL that is up (base fallback). A pickup is skipped when it does not fit (QUALIS: with
 * PARK after it) or no TIP is reachable with the balls still to come.
 */
public abstract class FicThreeTipAutoR1 extends FicThreeTipAuto {
    @Override
    protected String routeName() { return "R1"; }

    @Override
    protected void route() {
        step = "shoot 1";
        shoot(2.0);

        step = "partner pre-loads";
        partnerPickup();
        step = "shoot 2a";
        leavePartnerPickup(2.5);
        shoot(2.0);

        if (!worthPull(FLOWER_FAR, BALLS_PER_VOLLEY * 3)) return;
        step = "far flower";
        pull(FLOWER_FAR);
        step = "shoot 2b";
        shoot(2.5);

        if (!worthPull(FLOWER_SIDE, BALLS_PER_VOLLEY * 2)) return;
        step = "side flower";
        if (shortTipCheck) watchRise(true);
        pull(FLOWER_SIDE);
        // TIP 2 seen short at the end of the pull: the load completes it now, and PLAYOFFS takes the GARDEN to the
        // first CELL, which that TIP raises (2 TIPs and 4 POLLEN waiting for TELEOP).
        boolean shortTip2 = shortTipSeen();
        step = "shoot 3a";
        shoot(3.0);
        if (shortTip2) {
            if (!worthGardenForTeleop()) return;
            step = "garden";
            garden();
            step = "shoot 3b";
            shoot(2.0);
            return;
        }

        if (!worthGarden(BALLS_PER_VOLLEY)) return;
        step = "garden";
        garden();
        step = "shoot 3b";
        shoot(2.0);
    }
}
