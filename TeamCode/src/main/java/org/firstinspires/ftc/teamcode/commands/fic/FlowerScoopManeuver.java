package org.firstinspires.ftc.teamcode.commands.fic;

import org.firstinspires.ftc.teamcode.constants.FicBotConstants.FlowerPickup;

import java.util.ArrayList;
import java.util.List;

/**
 * The pala pickup at a FLOWER as a list of timed, open-loop legs, built from {@link FlowerPickup} (Panels) when the
 * maneuver starts: pala down, approach, contact (slower, from {@link FlowerPickup#CONTACT_ZONE_M} before the bar
 * touches the FLOWER), push, unjam (back off and in again), back out, pala up, collect (drive in again with the pala
 * up), tail (intake only).
 *
 * <p>Pure logic, so the pala test and the TeleOp share it: the caller asks {@link #update} each loop for the leg and
 * applies its drive power and pala position. Robot-centric forward power only; the intake stays on for the whole
 * maneuver (the caller runs it).
 */
public final class FlowerScoopManeuver {
    /** One leg: drive straight at forward power for seconds, with the pala down or up. */
    public static final class Leg {
        public final String name;
        public final double seconds, forward;
        public final boolean palaDown;

        Leg(String name, double seconds, double forward, boolean palaDown) {
            this.name = name; this.seconds = seconds; this.forward = forward; this.palaDown = palaDown;
        }
    }

    private final List<Leg> legs;
    private int index = 0;
    private double legStart = Double.NaN;

    /** @param dual pala B (two servos): longer stroke and back-out */
    public FlowerScoopManeuver(boolean dual) {
        legs = plan(dual);
    }

    private FlowerScoopManeuver(List<Leg> legs) {
        this.legs = legs;
    }

    /**
     * The maneuver from the contact on (push, unjam, back out, stow, collect, tail), with the current Panels values.
     * The AUTO (FicThreeTipAuto.pull()) lowers the pala and drives in to the contact itself, closed loop on the
     * FLOWER's line, then runs these legs, so the same {@link FlowerPickup} values tune the test, the TeleOp and the
     * AUTO.
     */
    public static FlowerScoopManeuver fromContact(boolean dual) {
        return new FlowerScoopManeuver(afterContact(dual));
    }

    /** The legs from the first push on. */
    public static List<Leg> afterContact(boolean dual) {
        List<Leg> all = plan(dual);
        for (int i = 0; i < all.size(); i++)
            if (all.get(i).name.equals("push")) return new ArrayList<>(all.subList(i, all.size()));
        return all;
    }

    /** Total time of {@link #afterContact} with the current Panels values (s). */
    public static double afterContactSeconds(boolean dual) {
        double s = 0.0;
        for (Leg leg : afterContact(dual)) s += leg.seconds;
        return s;
    }

    /** Open-loop speed at a drive power (m/s), from {@link FlowerPickup#MPS_PER_POWER}; never below 0.05. */
    public static double mps(double power) {
        return Math.max(0.05, FlowerPickup.MPS_PER_POWER * (Math.abs(power) - FlowerPickup.DEADBAND_POWER));
    }

    /** The legs with the current Panels values. */
    public static List<Leg> plan(boolean dual) {
        double deploy = dual ? FlowerPickup.DEPLOY_DUAL_S : FlowerPickup.DEPLOY_S;
        double back = dual ? FlowerPickup.STOW_BACK_DUAL_M : FlowerPickup.STOW_BACK_M;
        double approach = FlowerPickup.APPROACH_POWER;
        // the contact leg covers the zone before the bar's touch plus the bar's reach (the front's last metres)
        boolean soft = FlowerPickup.CONTACT_ZONE_M > 0.0;
        double reach = dual ? FlowerPickup.DUAL_PALA_REACH_M : FlowerPickup.PALA_REACH_M;
        double zone = soft ? Math.min(FlowerPickup.CONTACT_ZONE_M + reach, FlowerPickup.START_GAP_M) : 0.0;
        // no contact zone: the whole approach, and the drive in after an unjam, at the approach power
        double contact = soft ? FlowerPickup.CONTACT_POWER : approach;
        List<Leg> l = new ArrayList<>();
        l.add(new Leg("deploy", deploy, 0.0, true));
        if (FlowerPickup.START_GAP_M - zone > 0.0)
            l.add(new Leg("approach", (FlowerPickup.START_GAP_M - zone) / mps(approach), approach, true));
        l.add(new Leg("contact", zone / mps(contact) + FlowerPickup.APPROACH_EXTRA_S, contact, true));
        l.add(new Leg("push", FlowerPickup.PUSH_S, FlowerPickup.PUSH_POWER, true));
        for (int k = 0; FlowerPickup.UNJAM && k < FlowerPickup.UNJAM_TIMES; k++) {
            l.add(new Leg("unjam back", FlowerPickup.UNJAM_BACK_M / mps(approach), -approach, true));
            l.add(new Leg("unjam in", FlowerPickup.UNJAM_BACK_M / mps(contact) + FlowerPickup.APPROACH_EXTRA_S / 2, contact, true));
            l.add(new Leg("push", FlowerPickup.PUSH_S / 2, FlowerPickup.PUSH_POWER, true));
        }
        if (FlowerPickup.INTAKE_HOLD_S > 0.0) l.add(new Leg("intake hold", FlowerPickup.INTAKE_HOLD_S, 0.0, true));
        double backPower = FlowerPickup.BACK_POWER;
        l.add(new Leg("back out", back / mps(backPower), -backPower, true));
        if (FlowerPickup.COLLECT) {
            // the pala is up and the intake free: drive in again to pick up what came out and stayed in front
            l.add(new Leg("stow", deploy, 0.0, false));
            l.add(new Leg("collect", back / mps(backPower) + FlowerPickup.COLLECT_EXTRA_S, backPower, false));
        }
        l.add(new Leg("tail", FlowerPickup.TAIL_S, 0.0, false));
        return l;
    }

    /** Total time of the legs with the current Panels values (s). */
    public static double seconds(boolean dual) {
        double s = 0.0;
        for (Leg leg : plan(dual)) s += leg.seconds;
        return s;
    }

    /**
     * @param t any clock in seconds (the first call starts the maneuver)
     * @return the leg to apply now, or null once the maneuver is over
     */
    public Leg update(double t) {
        if (Double.isNaN(legStart)) legStart = t;
        while (index < legs.size() && t - legStart >= legs.get(index).seconds) {
            legStart += legs.get(index).seconds;
            index++;
        }
        return index < legs.size() ? legs.get(index) : null;
    }

    public boolean done() {
        return index >= legs.size();
    }
}
