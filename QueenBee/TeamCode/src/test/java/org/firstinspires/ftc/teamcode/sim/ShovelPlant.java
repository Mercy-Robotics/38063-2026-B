package org.firstinspires.ftc.teamcode.sim;

/**
 * The v2 FLOWER shovel: a full-width shovel on corner pivots, used only at a FLOWER (the user's decision of
 * 2026-12-13; ARCHITECTURE.md 10.2; M1-PLAN.md 3.3). It never picks up loose balls, so this plant has no ball pickup
 * and names only the stowed pose and the FLOWER-side range.
 *
 * <p>Model (TEST-PLAN.md 6.3, M1): a rate-limited pose about the corner pivots following one position command (servo
 * units [0, 1], 0 = stowed), one or two feedback channels (a second corner pivot reads the same pose with a small
 * skew). Every number here is a placeholder [WAIT SHOVEL-SPEC-v2]: the range, the rate, the channel count, and the
 * feedback map. The ball drain down the shovel comes with the balls (M5).
 */
final class ShovelPlant {
    /** Placeholder pose range, stowed (0) to the far FLOWER-side pose (1) [WAIT SHOVEL-SPEC-v2]. */
    static final double RANGE_RAD = StrictMath.toRadians(90.0);
    /** Placeholder pivot rate [WAIT SHOVEL-SPEC-v2]. */
    static final double RATE_RAD_PER_S = StrictMath.toRadians(180.0);
    /** Placeholder lag [WAIT SHOVEL-SPEC-v2]. */
    static final double LAG_S = 0.04;
    /** Placeholder skew of the second pivot's reading [WAIT SHOVEL-SPEC-v2]. */
    static final double SECOND_PIVOT_SKEW_V = 0.01;

    final int channels;
    final ServoPlant pivot;
    final double[] feedbackV = new double[2];

    ShovelPlant(SimNoise noise, int channels) {
        this.channels = Math.max(1, Math.min(2, channels));
        pivot = new ServoPlant(noise, 0.0, RANGE_RAD, RATE_RAD_PER_S, LAG_S, 0.0, 0.01);
    }

    void step(double h) {
        pivot.step(h);
        feedbackV[0] = pivot.feedbackV;
        feedbackV[1] = channels == 2 ? pivot.feedbackV + SECOND_PIVOT_SKEW_V : 0.0;
    }
}
