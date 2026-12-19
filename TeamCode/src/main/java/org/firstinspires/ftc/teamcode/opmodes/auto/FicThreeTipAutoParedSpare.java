package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Fic Pared with a spare POLLEN for TIP 2 (twin study, 19-dec; not for the robot yet). The first CELL holds 3 NECTAR,
 * so 3 POLLEN tip it (FIRST_START_NEED, guide 12.3): only 3 pre-loads go there and the 4th goes to the second CELL once
 * TIP 1 has raised it, so TIP 2 gets 9 POLLEN for 8 needed. The spare must leave before the next pickup (G407: 4 on
 * board), and the second CELL's mouth is only seen from SHOOT_SECOND:
 * wall (3) -> SHOOT_SECOND (1) -> side FLOWER -> SHOOT_SECOND (4) -> far FLOWER -> SHOOT_SECOND (4) -> PARK.
 * If the second CELL still reads down at SHOOT_SECOND (TIP 1 short), shoot()'s fallback takes the spare to the first.
 */
public abstract class FicThreeTipAutoParedSpare extends FicThreeTipAutoPared {
    /** Latest time to wait at SHOOT_SECOND for TIP 1 to raise the second CELL [twin: TIP 1 with 3 POLLEN by 7.6 s]. */
    static final double SPARE_WAIT_S = 9.0;

    @Override
    protected String routeName() { return "Pared Spare"; }

    @Override
    protected void route() {
        segment("shoot 1");
        volley(aimFor(true), true, true, Math.min(carried, need[0] - inCell[0]));
        fromWall = false;

        segment("spare");
        // TIP 1 with 3 POLLEN comes 3-5 s after the volley (twin: 5.3-7.6 s), and the robot reaches SHOOT_SECOND at
        // ~6.5 s: while the second CELL still reads down, wait for it to rise (up to SPARE_WAIT_S) before shoot()'s
        // fallback calls TIP 1 short and takes the spare to the first CELL (twin, 19-dec: 2 of 10 red runs detoured
        // and lost the far FLOWER).
        double[] aim = aimFor(false);
        if (carried > 0 && !firstUp) {
            travel(pose(aim), 1.5 * travelS(red(follower.pose()), aim) + 1.0);
            int r = volley(aim, false, true, carried);
            while (r < 0 && t() < SPARE_WAIT_S && opModeIsActive()) r = volley(aim, false, true, carried);
            if (r < 0) shoot(2.5);
        } else shoot(2.5);

        // Side FLOWER first: the far one is the last pickup, with short legs, so its time check (PARK after the volley)
        // has the least to estimate (twin, 19-dec: far first, the side FLOWER fit only 1 run in 10).
        if (!inTime(beforeFlower(FLOWER_SIDE), pullSeconds(), FLOWER_SIDE, false)) return;
        segment("side flower");
        pull(FLOWER_SIDE);
        segment("shoot 2");
        shoot(2.5);

        if (!inTime(beforeFlower(FLOWER_FAR), pullSeconds(), FLOWER_FAR, false)) return;
        segment("far flower");
        pull(FLOWER_FAR);
        drive(pose(beforeFlower(FLOWER_FAR)), 1.5);
        segment("shoot 3");
        shoot(3.0);
    }
}
