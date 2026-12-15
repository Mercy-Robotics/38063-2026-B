package org.firstinspires.ftc.teamcode.math;

/**
 * The standard normal distribution for P(make) (SHOT-PHYSICS.md 12.1): {@link #cdf} by the Abramowitz and Stegun 26.2.17
 * rational form (absolute error under 7.5e-8), {@link #pdf} with one {@code StrictMath.exp}. No allocation, deterministic.
 */
public final class NormalCdf {
    /** 1 / sqrt(2 pi). */
    public static final double INV_SQRT_2PI = 0.3989422804014327;

    private static final double P = 0.2316419;
    private static final double B1 = 0.319381530;
    private static final double B2 = -0.356563782;
    private static final double B3 = 1.781477937;
    private static final double B4 = -1.821255978;
    private static final double B5 = 1.330274429;

    private NormalCdf() {
    }

    /** The standard normal density phi(z). */
    public static double pdf(double z) {
        return INV_SQRT_2PI * StrictMath.exp(-0.5 * z * z);
    }

    /** The standard normal CDF Phi(z) (A&S 26.2.17). NaN in, NaN out; beyond +/-38 it is exactly 1 or 0. */
    public static double cdf(double z) {
        if (Double.isNaN(z)) {
            return Double.NaN;
        }
        if (z > 38.0) {
            return 1.0;
        }
        if (z < -38.0) {
            return 0.0;
        }
        double a = Math.abs(z);
        double t = 1.0 / (1.0 + P * a);
        double poly = t * (B1 + t * (B2 + t * (B3 + t * (B4 + t * B5))));
        double upper = pdf(a) * poly;
        return z >= 0.0 ? 1.0 - upper : upper;
    }

    /** {@link #cdf} under the spec's name (SHOT-PHYSICS.md 19). */
    public static double phi(double z) {
        return cdf(z);
    }

    /** Phi(b) - Phi(a), the probability of a standard normal in [a, b] (0 when b <= a). */
    public static double interval(double a, double b) {
        if (!(b > a)) {
            return 0.0;
        }
        return cdf(b) - cdf(a);
    }
}
