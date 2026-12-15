package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.SplittableRandom;

/**
 * S1, the REV Color Sensor V3 in the lane (TEST-PLAN.md 6.3 S1 row): a reading types a ball only if the ball was inside
 * the 30 mm window for at least half of the sensor's integration period ending at the read time; then the color is
 * right with probability 0.98 [est]; otherwise the reading is washed out (low saturation, so the robot's
 * {@code ColorClassifier} says UNKNOWN). A fast POLLEN at full indexer speed is in the window about 10 ms, so it is often
 * missed; at {@code TYPE_SPEED} it is seen.
 *
 * <p>Raw values: a hue per color (POLLEN yellow, NECTAR red or blue) at saturation 0.65, scaled to Color V3 counts
 * [est]; proximity 12 mm with a ball at the window, {@link #EMPTY_DIST_MM} with none (the M1 value).
 */
public final class S1Model {
    /** Integration period (s): about 24 ms [VERIFY the Color V3 setting]. */
    public static final double INTEGRATION_S = 0.024;
    /** Right color when seen [est]. */
    public static final double P_CORRECT = 0.98;
    /** What S1 reports with nothing in front of it (the M1 value) [est]. */
    public static final double EMPTY_DIST_MM = 200.0;
    /** Proximity with a ball at the window (mm) [est]. */
    public static final double BALL_DIST_MM = 12.0;
    /** Hues (deg) of the pieces under S1's light [est, S1 bench test M9]. */
    public static final double HUE_POLLEN = 62.0;
    public static final double HUE_RED = 5.0;
    public static final double HUE_BLUE = 220.0;
    /** Saturation of a seen ball and of a washed-out reading [est]. */
    public static final double SAT_SEEN = 0.65;
    public static final double SAT_WASHED = 0.10;
    /** Counts at full value (Color V3 raw scale) [est]. */
    public static final double FULL_COUNTS = 900.0;

    private final SplittableRandom rng;
    /** Last reading (raw counts and proximity). */
    public int red;
    public int green;
    public int blue;
    public int alpha;
    public double distMm = EMPTY_DIST_MM;
    /** The ball the last reading typed (null: none typed), and whether its color was right. */
    public Ball typed;
    public boolean typedRight;
    /** Readings that typed a ball, and readings that saw a ball but could not type it. */
    public int typedCount;
    public int washedCount;

    public S1Model(long seed) {
        rng = new SplittableRandom(seed);
    }

    /** One read at {@code tNs} over the path's balls. */
    public void read(IndexerPath path, long tNs) {
        long periodNs = (long) (INTEGRATION_S * 1e9);
        long from = tNs - periodNs;
        Ball best = null;
        long bestNs = 0L;
        boolean anyAtWindow = false;
        for (int i = 0; i < path.count; i++) {
            Ball b = path.balls[i];
            if (b.s1EnterNs == Long.MIN_VALUE) {
                continue;
            }
            long exit = b.s1ExitNs == Long.MAX_VALUE ? tNs : b.s1ExitNs;
            long in = Math.min(exit, tNs) - Math.max(b.s1EnterNs, from);
            if (b.s1ExitNs == Long.MAX_VALUE) {
                anyAtWindow = true;
            }
            if (in > bestNs) {
                bestNs = in;
                best = b;
            }
        }
        typed = null;
        typedRight = false;
        if (best != null && bestNs * 2 >= periodNs) {
            boolean right = rng.nextDouble() < P_CORRECT;
            double hue = right ? hueOf(best) : wrongHue(best);
            set(hue, SAT_SEEN, 0.8);
            distMm = BALL_DIST_MM;
            typed = best;
            typedRight = right;
            typedCount++;
        } else if (best != null || anyAtWindow) {
            set(HUE_POLLEN, SAT_WASHED, 0.5);
            distMm = BALL_DIST_MM + 10.0;
            washedCount++;
        } else {
            red = 0;
            green = 0;
            blue = 0;
            alpha = 0;
            distMm = EMPTY_DIST_MM;
        }
    }

    /** The hue a ball shows. */
    public static double hueOf(Ball b) {
        if (b.piece == Ball.POLLEN) {
            return HUE_POLLEN;
        }
        return b.color == Alliance.RED ? HUE_RED : HUE_BLUE;
    }

    private double wrongHue(Ball b) {
        // A wrong reading: one of the other two colors, never the right one.
        double h = hueOf(b);
        double[] others = {HUE_POLLEN, HUE_RED, HUE_BLUE};
        double pick = others[rng.nextInt(3)];
        return pick == h ? (h == HUE_POLLEN ? HUE_BLUE : HUE_POLLEN) : pick;
    }

    /** Sets the raw counts from hue (deg), saturation, and value (0 to 1). */
    private void set(double hueDeg, double sat, double value) {
        double c = value * sat;
        double hp = hueDeg / 60.0;
        double x = c * (1.0 - Math.abs(hp % 2.0 - 1.0));
        double r1;
        double g1;
        double b1;
        if (hp < 1) {
            r1 = c; g1 = x; b1 = 0;
        } else if (hp < 2) {
            r1 = x; g1 = c; b1 = 0;
        } else if (hp < 3) {
            r1 = 0; g1 = c; b1 = x;
        } else if (hp < 4) {
            r1 = 0; g1 = x; b1 = c;
        } else if (hp < 5) {
            r1 = x; g1 = 0; b1 = c;
        } else {
            r1 = c; g1 = 0; b1 = x;
        }
        double m = value - c;
        red = (int) StrictMath.rint((r1 + m) * FULL_COUNTS);
        green = (int) StrictMath.rint((g1 + m) * FULL_COUNTS);
        blue = (int) StrictMath.rint((b1 + m) * FULL_COUNTS);
        alpha = (int) StrictMath.rint(value * FULL_COUNTS);
    }
}
