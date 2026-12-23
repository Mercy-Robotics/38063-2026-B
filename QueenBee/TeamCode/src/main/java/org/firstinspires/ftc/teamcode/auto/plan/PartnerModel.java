package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.world.PartnerPreset;

/**
 * What the planner assumes the partner does in AUTO, from the INIT preset. There is no radio link (R704), so the preset
 * is the only coordination. AUTO seconds [est]. Pure, allocation-free.
 */
public final class PartnerModel {
    /** When each preset's volley into our up CELL lands (s) [est]. */
    public static final double P2_VOLLEY_S = 3.0;
    public static final double P3_VOLLEY_S = 8.0;
    public static final double P4_VOLLEY_S = 22.0;
    /** P3 takes the alliance-wall FLOWER after its tip (s). */
    public static final double P3_FLOWER_S = 9.0;
    /** [est] */
    public static final double PARTNER_HIT = 0.85;
    private PartnerModel() {
    }

    /** The partner's volley time (s), or NaN when the preset has none. */
    public static double volleyTimeS(int preset) {
switch (PartnerPreset.of(preset)) {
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

    /** Its 4 pre-loads. */
    public static int volleyBalls(int preset) {
        return Double.isNaN(volleyTimeS(preset)) ? 0 : 4;
    }

    /** The share of our GARDEN the partner leaves us. */
    public static double gardenAvail(int preset, PlannerConfig c) {
        return PartnerPreset.of(preset) == PartnerPreset.P5_TAKES_GARDEN ? c.partnerClaimAvail : 1.0;
    }

    /** The share of our FLOWER {@code f} (0 alliance wall, 1 rear) left for a pull starting at {@code tS}. */
    public static double flowerAvail(int preset, int f, double tS, PlannerConfig c) {
        if (f == 0 && PartnerPreset.of(preset) == PartnerPreset.P3_TIPS_THEN_FLOWER && tS >= P3_FLOWER_S) {
            return c.partnerClaimAvail;
        }
        return 1.0;
    }

    /** False for an unknown partner: then our park is insured. */
    public static boolean partnerParks(int preset) {
return PartnerPreset.of(preset) != PartnerPreset.P0_UNKNOWN;
    }

    /** The park spot the partner takes, or -1. */
    public static int partnerParkSpot(int preset, PlannerConfig c) {
        return PartnerPreset.of(preset) == PartnerPreset.P6_DONOR ? c.p6ParkSpot : -1;
    }

    /** P6: the staged row is a source. */
    public static boolean hasDropRow(int preset) {
        return PartnerPreset.of(preset) == PartnerPreset.P6_DONOR;
    }
}
