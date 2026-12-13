package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Route R1: the first 3-TIP order, then PARK.
 *  TIP 1: the pre-load into the first CELL.
 *  TIP 2: the partner's pre-loads, then the far FLOWER, into the second CELL.
 *  TIP 3: the side FLOWER, then the GARDEN, into the first CELL (raised again after TIP 2).
 * In QUALIS a pickup is skipped when it and its volley would leave no time to PARK.
 */
public abstract class FicThreeTipAutoR1 extends FicThreeTipAuto {
    /** Pickup + travel to the volley, for the QUALIS check [supuesto, twin legs]. */
    static final double FAR_FLOWER_S = 6.0, SIDE_FLOWER_S = 7.0, GARDEN_S = 4.0;

    @Override
    protected String routeName() { return "R1"; }

    @Override
    protected void route() {
        step = "shoot 1";
        drive(pose(SHOOT_FIRST), 2.0);
        volley(SHOOT_FIRST);

        step = "partner pre-loads";
        partnerPickup();
        step = "shoot 2a";
        leavePartnerPickup(2.5, SHOOT_SECOND);
        volley(SHOOT_SECOND);
        if (!fits(FAR_FLOWER_S + VOLLEY_S, SHOOT_SECOND)) return;
        step = "far flower";
        pull(FLOWER_FAR);
        step = "shoot 2b";
        drive(pose(SHOOT_SECOND), 2.0);
        volley(SHOOT_SECOND);

        if (!fits(SIDE_FLOWER_S + VOLLEY_S, SHOOT_FIRST)) return;
        step = "side flower";
        pull(FLOWER_SIDE);
        step = "shoot 3a";
        travel(pose(SHOOT_FIRST), 2.5);
        volley(SHOOT_FIRST);
        if (!fits(GARDEN_S + VOLLEY_S, SHOOT_FIRST)) return;
        step = "garden";
        garden();
        step = "shoot 3b";
        drive(pose(SHOOT_FIRST), 1.5);
        volley(SHOOT_FIRST);
    }
}
