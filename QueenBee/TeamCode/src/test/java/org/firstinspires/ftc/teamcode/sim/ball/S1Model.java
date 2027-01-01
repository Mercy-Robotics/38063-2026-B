package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.SplittableRandom;

/**
 * S1 color sensor: the chip measures once per period (random phase) and holds the value. Proximity is an instant, color
 * is typed only if a ball was in the window for half the integration, then right with probability 0.98 [est]; else
 * washed out.
 */
public final class S1Model {
    /** Color integration (s): 25 ms at the SDK's 16 bit, whatever the rate [datasheet]. */
    public static final double INTEGRATION_S = 0.025;
    /** Measurement periods (s) as the robot code sets them; the SDK's own default is 0.1 for both. */
    public double proximityPeriodS = 0.00625;
    public double colorPeriodS = 0.025;
    /** Right color when seen [est]. */
    public static final double P_CORRECT = 0.98;
    /** What S1 reports with nothing in front of it [est]. */
    public static final double EMPTY_MIN_MM = 100.0;
    public static final double EMPTY_MAX_MM = 6.0 * 25.4; // the SDK's 6 in ceiling
    /** Proximity with a ball at the window (mm) [est]. */
    public static final double BALL_DIST_MM = 12.0;
    /** Hues (deg) of the pieces under S1's light [est, S1 bench test]. */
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
    public double distMm = EMPTY_MAX_MM;
    private final SplittableRandom empty = new SplittableRandom(1L); // apart from rng: color draws stay put
    /** The ball the last reading typed (null: none typed), and whether its color was right. */
    public Ball typed;
    public boolean typedRight;
    /** Readings that typed a ball, and readings that saw a ball but could not type it. */
    public int typedCount;
    public int washedCount;

    private final double proximityPhase;
    private final double colorPhase;
    private long proximityIndex = Long.MIN_VALUE;
    private long colorIndex = Long.MIN_VALUE;
    /** True when the last read found a new color measurement (the SDK then reads the data, one more transaction). */
    public boolean newColors;

    public S1Model(long seed) {
        rng = new SplittableRandom(seed);
        SplittableRandom phase = new SplittableRandom(~seed);
        proximityPhase = phase.nextDouble();
        colorPhase = phase.nextDouble();
    }

    /** One read at {@code tNs} over the path's balls: the last finished measurement of each kind. */
    public void read(IndexerPath path, long tNs) {
        long psNs = (long) (proximityPeriodS * 1e9);
        long lsNs = (long) (colorPeriodS * 1e9);
        long ps = Math.floorDiv(tNs - (long) (proximityPhase * psNs), psNs);
        long ls = Math.floorDiv(tNs - (long) (colorPhase * lsNs), lsNs);
        newColors = ls != colorIndex;
        if (newColors) {
            colorIndex = ls;
            measureColor(path, ls * lsNs + (long) (colorPhase * lsNs), tNs);
        }
        if (ps != proximityIndex) {
            proximityIndex = ps;
            long at = ps * psNs + (long) (proximityPhase * psNs);
            distMm = emptyMm(empty);
            for (int i = 0; i < path.count; i++) {
                Ball b = path.balls[i];
                if (b.s1EnterNs != Long.MIN_VALUE && b.s1EnterNs <= at && at < b.s1ExitNs) {
                    distMm = BALL_DIST_MM;
                }
            }
        }
    }

    private void measureColor(IndexerPath path, long endNs, long tNs) {
        long periodNs = (long) (INTEGRATION_S * 1e9);
        long from = endNs - periodNs;
        Ball best = null;
        long bestNs = 0L;
        for (int i = 0; i < path.count; i++) {
            Ball b = path.balls[i];
            if (b.s1EnterNs == Long.MIN_VALUE) {
                continue;
            }
            long exit = b.s1ExitNs == Long.MAX_VALUE ? tNs : b.s1ExitNs;
            long in = Math.min(exit, endNs) - Math.max(b.s1EnterNs, from);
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
            typed = best;
            typedRight = right;
            typedCount++;
        } else if (best != null) {
            set(HUE_POLLEN, SAT_WASHED, 0.5);
            washedCount++;
        } else {
            red = 0;
            green = 0;
            blue = 0;
            alpha = 0;
        }
    }

    /** One empty-lane proximity reading. MEASURE the lane's real range. */
    public static double emptyMm(SplittableRandom r) {
        return r.nextDouble(EMPTY_MIN_MM, EMPTY_MAX_MM);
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
