package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.SplittableRandom;

/**
 * S1, a REV Color Sensor V3 behind the window in wall L. It measures by itself at a fixed rate: the distance in one short
 * flash, the color over {@link #INTEGRATION_S}; a read gets the last finished measurement. It looks along seven rays at the
 * ball's wall, or through a hole at the far wall. A color is right with probability 0.98 [est], or washed out when too
 * little light came back.
 */
public final class S1Model {
    /** The color's integration at 16 bits (s, chip data sheet). */
    public static final double INTEGRATION_S = 0.025;
    /** Time between measurements (s): the robot sets 25 ms; the SDK's own default is 100 ms. */
    public static final double PERIOD_S = Double.parseDouble(System.getProperty("s1Period", "0.025"));
    /** The chip: 2.2 mm behind wall L's face, this far left of and above the lane (m, CAD). */
    private static final double CHIP_Y_M = 0.0545;
    private static final double CHIP_Z_M = 0.0475;
    /** The lane's floor (m) and half the sensor's view (rad) [est]. */
    private static final double LANE_Z_M = 0.006;
    private static final double VIEW_RAD = 0.21;
    /** The color needs this share of the light an unbroken wall gives back [est]. */
    private static final double MIN_LIGHT = 0.5;
    /** Right color when seen [est]. */
    public static final double P_CORRECT = 0.98;
    /** What S1 reports with nothing in front of it [est]. */
    public static final double EMPTY_DIST_MM = 200.0;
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
    public double distMm = EMPTY_DIST_MM;
    /** The ball the last reading typed (null: none typed), and whether its color was right. */
    public Ball typed;
    public boolean typedRight;
    /** Readings that typed a ball, and readings that saw a ball but could not type it. */
    public int typedCount;
    public int washedCount;

    private long lastNs = Long.MIN_VALUE;
    private long startNs;
    private double got;
    private Ball lit;
    private Ball near;
    private double share;

    public S1Model(long seed) {
        rng = new SplittableRandom(seed);
    }

    /** One physics step: the chip measures on its own clock. */
    public void sample(IndexerPath path, long tNs) {
        if (lastNs == Long.MIN_VALUE) {
            lastNs = tNs;
            startNs = tNs;
            return;
        }
        double h = (tNs - lastNs) * 1e-9;
        lastNs = tNs;
        double in = (tNs - startNs) * 1e-9;
        if (in <= INTEGRATION_S + 1e-9) {
            near = null;
            light(path);
            if (near != null && near != lit) {
                if (got * 2.0 < in) {
                    got = 0.0; // the newer ball has most of the time left
                    lit = near;
                }
            }
            got += near == lit && near != null ? h * Math.min(1.0, share) : 0.0;
        }
        if (in >= PERIOD_S - 1e-9) {
            startNs = tNs;
            near = null;
            publish(light(path));
            got = 0.0;
            lit = null;
        }
    }

    /** The mean of 1/d^2 over the view; {@link #near} is the ball in it, {@link #share} its light against a whole wall's. */
    private double light(IndexerPath path) {
        double best = 0.0;
        for (int i = 0; i < path.count; i++) {
            Ball b = path.balls[i];
            double x = IndexerPath.S1_S - b.s;
            if (Math.abs(x) > b.radius()) {
                continue;
            }
            double z = CHIP_Z_M - LANE_Z_M - b.radius();
            double sum = 0.0;
            for (int k = 0; k < 7; k++) {
                double a = k * Math.PI / 3.0;
                double w = k == 6 ? 0.0 : Math.sin(VIEW_RAD);
                double d = BallHoles.range(b, x, CHIP_Y_M, z, w * Math.cos(a), -Math.sqrt(1.0 - w * w), w * Math.sin(a));
                sum += 1.0 / (d * d) / 7.0;
            }
            if (sum > best) {
                best = sum;
                near = b;
                double whole = CHIP_Y_M - b.radius();
                share = sum * whole * whole;
            }
        }
        return best;
    }

    private void publish(double inv) {
        typed = null;
        typedRight = false;
        distMm = inv > 0.0 ? Math.min(EMPTY_DIST_MM, 1000.0 / Math.sqrt(inv)) : EMPTY_DIST_MM;
        if (lit != null && got >= MIN_LIGHT * INTEGRATION_S) {
            boolean right = rng.nextDouble() < P_CORRECT;
            set(right ? hueOf(lit) : wrongHue(lit), SAT_SEEN, 0.8);
            typed = lit;
            typedRight = right;
            typedCount++;
        } else if (lit != null || inv > 0.0) {
            set(HUE_POLLEN, SAT_WASHED, 0.5);
            washedCount++;
        } else {
            red = 0;
            green = 0;
            blue = 0;
            alpha = 0;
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
