package org.firstinspires.ftc.teamcode.world;

/**
 * The partner's pre-match plan entered in INIT: the only coordination in AUTO, since robots may not talk (R704). The order
 * is the log order and the {@code World.PARTNER_PRESET} index: append only.
 */
public enum PartnerPreset {
    /** nothing known (the safe default: we stay out of shared lanes and the GARDEN unless clear). */
    P0_UNKNOWN,
    /** LEAVE and PARK only. */
    P1_LEAVE_PARK,
    /** fires its 4 pre-loads into our starting up CELL early. */
    P2_SHOOTS_FIRST,
    /** tips with its pre-loads at about 8 s, then takes the alliance-wall FLOWER. */
    P3_TIPS_THEN_FLOWER,
    /** tips late, from behind the CELL. */
    P4_TIPS_LATE,
    /** takes our GARDEN first. */
    P5_TAKES_GARDEN,
    /** Stages its 4 pre-loads on the tiles touching it (G304.G), holds still, then leaves and parks. */
    P6_DONOR,
    /** No partner on the field: its 4 pre-loads start in our LOADING ZONE, and nobody shares our half. */
    P7_NO_SHOW;

    private static final PartnerPreset[] VALUES = values();

    /** The preset of an index, or {@link #P0_UNKNOWN} for a bad one. */
    public static PartnerPreset of(int index) {
        return index >= 0 && index < VALUES.length ? VALUES[index] : P0_UNKNOWN;
    }
}
