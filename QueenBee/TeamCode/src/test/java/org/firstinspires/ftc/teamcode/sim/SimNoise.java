package org.firstinspires.ftc.teamcode.sim;

import java.util.SplittableRandom;

/**
 * Seeded noise for the sim (ARCHITECTURE.md 19: {@code SplittableRandom} only, no wall clock). Each plant gets its own
 * stream split from the world's root at construction, so adding a draw in one plant never shifts another plant's
 * numbers. Gaussians by Box-Muller with {@code StrictMath}, so a seed gives the same numbers on every JVM.
 */
final class SimNoise {
    private final SplittableRandom rng;
    private boolean haveSpare;
    private double spare;

    SimNoise(SplittableRandom rng) {
        this.rng = rng;
    }

    /** A uniform draw in [0, 1). */
    double uniform() {
        return rng.nextDouble();
    }

    /** A uniform draw in [lo, hi). */
    double uniform(double lo, double hi) {
        return lo + (hi - lo) * rng.nextDouble();
    }

    /** A standard normal draw. */
    double gaussian() {
        if (haveSpare) {
            haveSpare = false;
            return spare;
        }
        double u1 = rng.nextDouble();
        double u2 = rng.nextDouble();
        if (u1 < 1e-300) {
            u1 = 1e-300;
        }
        double r = StrictMath.sqrt(-2.0 * StrictMath.log(u1));
        double a = 2.0 * StrictMath.PI * u2;
        spare = r * StrictMath.sin(a);
        haveSpare = true;
        return r * StrictMath.cos(a);
    }

    /** A normal draw with the given standard deviation. */
    double gaussian(double sigma) {
        return sigma == 0.0 ? 0.0 : sigma * gaussian();
    }

    /** True with probability {@code p}. */
    boolean chance(double p) {
        return rng.nextDouble() < p;
    }
}
