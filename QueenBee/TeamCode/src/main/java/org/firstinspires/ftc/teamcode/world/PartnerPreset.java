package org.firstinspires.ftc.teamcode.world;

/**
 * The partner's pre-match plan entered in INIT (AUTO-PLANNER.md 4.4; AUTONOMY.md 4.5). There is no radio link (R704), so
 * this is the only coordination in AUTO. No team is named anywhere. Contract file: only the integrator changes it. Code
 * order is the log order and the {@code QbTuning.World.PARTNER_PRESET} index: append only.
 */
public enum PartnerPreset {
    /** P0: nothing known (the safe default: stay out of shared lanes and the GARDEN unless clear). */
    P0_UNKNOWN,
    /** P1: LEAVE and PARK only. */
    P1_LEAVE_PARK,
    /** P2: fires its 4 pre-loads into our starting up CELL early. */
    P2_SHOOTS_FIRST,
    /** P3: tips with its pre-loads at about 8 s, then takes the alliance-wall FLOWER. */
    P3_TIPS_THEN_FLOWER,
    /** P4: tips late, from behind the CELL. */
    P4_TIPS_LATE,
    /** P5: takes our GARDEN first. */
    P5_TAKES_GARDEN,
    /** P6 (new): stages its 4 pre-loads on the tiles touching it (G304.G), holds still, then leaves and parks. */
    P6_DONOR;

    private static final PartnerPreset[] VALUES = values();

    /** The preset of an index (the tunable or a log), or {@link #P0_UNKNOWN} for a bad one. No allocation. */
    public static PartnerPreset of(int index) {
        return index >= 0 && index < VALUES.length ? VALUES[index] : P0_UNKNOWN;
    }

    /** The short label for the INIT screen ("P0" to "P6"). */
    public String label() {
        return name().substring(0, 2);
    }
}
