package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.world.PartnerPreset;

/**
 * What the planner assumes the partner does in AUTO, from the INIT preset (AUTO-PLANNER.md 4.4; AUTONOMY.md 4.5). There
 * is no radio link (R704): the preset is the only coordination. The model gives
 * <ul>
 *   <li>the availability factor of each of our sources (a source the partner claims is worth
 *   {@code PlannerConfig.partnerClaimAvail} of its balls),</li>
 *   <li>the partner's volley into our up CELL, as a time and a ball count the search applies when a node's time passes
 *   it (P2, P3, P4),</li>
 *   <li>whether the partner earns its own AUTO PARK (the SWARM insurance on our park, AUTO-PLANNER.md 7.4), and the park
 *   spot it takes (ours must differ),</li>
 *   <li>for P6 DONOR: the staged row (a PARTNER_DROP lane at the declared spot, ready at 0 s) and the hold time.</li>
 * </ul>
 * Times are AUTO seconds [est from AUTO-PLANNER.md 4.4]. No team is named. Pure, allocation-free.
 */
public final class PartnerModel {
    /** P2's volley time, P3's tip volley time, and P4's late volley time (s) [est]. */
    public static final double P2_VOLLEY_S = 3.0;
    public static final double P3_VOLLEY_S = 8.0;
    public static final double P4_VOLLEY_S = 22.0;
    /** P3 takes the alliance-wall FLOWER after its tip (s). */
    public static final double P3_FLOWER_S = 9.0;
    /** The partner's hit chance in the model [est]. */
    public static final double PARTNER_HIT = 0.85;
    /** The partner's AUTO points when it leaves and parks (LEAVE 3 + PARK 5). */
    public static final double LEAVE_PARK_PTS = 8.0;

    private PartnerModel() {
    }

    /** The partner's volley into our up CELL: its time (s), or NaN when the preset has none. */
    public static double volleyTimeS(int preset) {
        PartnerPreset p = PartnerPreset.of(preset);
        switch (p) {
            case P2_SHOOTS_FIRST:
                return P2_VOLLEY_S;
            case P3_TIPS_THEN_FLOWER:
                return P3_VOLLEY_S;
            case P4_TIPS_LATE:
                return P4_VOLLEY_S;
            default:
                return Double.NaN;
        }
    }

    /** Balls in the partner's volley (its 4 pre-loads). */
    public static int volleyBalls(int preset) {
        return Double.isNaN(volleyTimeS(preset)) ? 0 : 4;
    }

    /** Availability factor of our GARDEN at time t. */
    public static double gardenAvail(int preset, PlannerConfig c) {
        return PartnerPreset.of(preset) == PartnerPreset.P5_TAKES_GARDEN ? c.partnerClaimAvail : 1.0;
    }

    /** Availability factor of our FLOWER f (0 alliance wall, 1 rear) for a pull starting at t. */
    public static double flowerAvail(int preset, int f, double tS, PlannerConfig c) {
        if (f == 0 && PartnerPreset.of(preset) == PartnerPreset.P3_TIPS_THEN_FLOWER && tS >= P3_FLOWER_S) {
            return c.partnerClaimAvail;
        }
        return 1.0;
    }

    /** The partner parks in AUTO (no SWARM insurance on ours). P0 is unknown: insure. */
    public static boolean partnerParks(int preset) {
        PartnerPreset p = PartnerPreset.of(preset);
        return p != PartnerPreset.P0_UNKNOWN;
    }

    /** The partner's own AUTO points (LEAVE and PARK) the alliance total counts, [est] per preset. */
    public static double partnerAutoPts(int preset) {
        return partnerParks(preset) ? LEAVE_PARK_PTS : 0.0;
    }

    /** The park spot the partner takes (-1: none known), so ours differs. */
    public static int partnerParkSpot(int preset, PlannerConfig c) {
        return PartnerPreset.of(preset) == PartnerPreset.P6_DONOR ? c.p6ParkSpot : -1;
    }

    /** P6: the staged row is a source. */
    public static boolean hasDropRow(int preset) {
        return PartnerPreset.of(preset) == PartnerPreset.P6_DONOR;
    }

    /**
     * P6's partner body blocks the drop row's far side until it leaves: true while the partner holds (the sweep must
     * stop at the row and not push on).
     */
    public static boolean donorHolding(int preset, double tS, PlannerConfig c) {
        return hasDropRow(preset) && tS < c.p6HoldUntilS;
    }
}
