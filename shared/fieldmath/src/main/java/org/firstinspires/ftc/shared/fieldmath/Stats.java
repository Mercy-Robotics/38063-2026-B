package org.firstinspires.ftc.shared.fieldmath;

import java.util.Arrays;

/**
 * Plain statistics for FieldLab (M2-PLAN.md 3.1): exact nearest-rank percentiles, mean, standard deviation, median,
 * fixed-bin histograms, a least-squares line, and a first-order (exponential) fit. Pure Java, no Android. The
 * {@code ...Sorted} and {@code ...InPlace} methods allocate nothing, so a hub card can call them on its own preallocated
 * buffers after the timed part; the convenience forms sort a copy.
 */
public final class Stats {
    private Stats() {
    }

    /**
     * The nearest-rank percentile of the first {@code n} values of an ascending array: the value at rank
     * {@code ceil(q * n)} (1-based, clamped to 1..n). {@code q} is a fraction (0.95 for p95). NaN when {@code n} is 0.
     */
    public static double nearestRankSorted(double[] sorted, int n, double q) {
        if (n <= 0) {
            return Double.NaN;
        }
        if (!(q >= 0 && q <= 1)) {
            throw new IllegalArgumentException("percentile fraction must be in [0, 1]: " + q);
        }
        int rank = (int) Math.ceil(q * n - 1e-9);
        if (rank < 1) {
            rank = 1;
        }
        if (rank > n) {
            rank = n;
        }
        return sorted[rank - 1];
    }

    /** Sorts the first {@code n} values in place (no allocation for primitive arrays) and returns the array. */
    public static double[] sortInPlace(double[] values, int n) {
        Arrays.sort(values, 0, n);
        return values;
    }

    /** The nearest-rank percentile of any values (sorts a copy). */
    public static double percentile(double[] values, double q) {
        double[] s = Arrays.copyOf(values, values.length);
        Arrays.sort(s);
        return nearestRankSorted(s, s.length, q);
    }

    /** The median as the nearest-rank p50 (so it is always one of the samples). */
    public static double median(double[] values) {
        return percentile(values, 0.5);
    }

    /** The mean of the first {@code n} values; NaN when {@code n} is 0. */
    public static double mean(double[] values, int n) {
        if (n <= 0) {
            return Double.NaN;
        }
        double sum = 0;
        for (int i = 0; i < n; i++) {
            sum += values[i];
        }
        return sum / n;
    }

    public static double mean(double[] values) {
        return mean(values, values.length);
    }

    /** The sample standard deviation (n - 1) of the first {@code n} values; 0 for fewer than 2 values. */
    public static double std(double[] values, int n) {
        if (n < 2) {
            return 0;
        }
        double m = mean(values, n);
        double ss = 0;
        for (int i = 0; i < n; i++) {
            double d = values[i] - m;
            ss += d * d;
        }
        return Math.sqrt(ss / (n - 1));
    }

    public static double std(double[] values) {
        return std(values, values.length);
    }

    /** The largest of the first {@code n} values; NaN when {@code n} is 0. */
    public static double max(double[] values, int n) {
        if (n <= 0) {
            return Double.NaN;
        }
        double m = values[0];
        for (int i = 1; i < n; i++) {
            if (values[i] > m) {
                m = values[i];
            }
        }
        return m;
    }

    /**
     * The fixed-bin index of a value: {@code floor(x / binWidth)} clamped to {@code [0, binCount - 1]}, so a negative value
     * lands in bin 0 and the last bin also holds every longer value (the {@code LoopTimer} rule).
     */
    public static int binOf(double x, double binWidth, int binCount) {
        if (!(x > 0)) {
            return 0;
        }
        double b = Math.floor(x / binWidth);
        return b >= binCount - 1 ? binCount - 1 : (int) b;
    }

    /** Fills {@code bins} (zeroed first) with the counts of the first {@code n} values. Allocation-free. */
    public static void histogram(double[] values, int n, double binWidth, long[] bins) {
        Arrays.fill(bins, 0);
        for (int i = 0; i < n; i++) {
            bins[binOf(values[i], binWidth, bins.length)]++;
        }
    }

    /** A least-squares line {@code y = slope * x + intercept}, with r squared (1 when y is constant and fit exactly). */
    public static final class Line {
        public final double slope;
        public final double intercept;
        public final double r2;
        public final int n;

        Line(double slope, double intercept, double r2, int n) {
            this.slope = slope;
            this.intercept = intercept;
            this.r2 = r2;
            this.n = n;
        }

        public double at(double x) {
            return slope * x + intercept;
        }
    }

    /** The least-squares line through the first {@code n} points; at least 2 points with distinct x. */
    public static Line fitLine(double[] x, double[] y, int n) {
        if (n < 2) {
            throw new IllegalArgumentException("a line needs 2 points, got " + n);
        }
        double mx = mean(x, n);
        double my = mean(y, n);
        double sxx = 0;
        double sxy = 0;
        double syy = 0;
        for (int i = 0; i < n; i++) {
            double dx = x[i] - mx;
            double dy = y[i] - my;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx == 0) {
            throw new IllegalArgumentException("a line needs distinct x values");
        }
        double slope = sxy / sxx;
        double intercept = my - slope * mx;
        double sse = 0;
        for (int i = 0; i < n; i++) {
            double e = y[i] - (slope * x[i] + intercept);
            sse += e * e;
        }
        double r2 = syy == 0 ? 1 : 1 - sse / syy;
        return new Line(slope, intercept, r2, n);
    }

    public static Line fitLine(double[] x, double[] y) {
        return fitLine(x, y, Math.min(x.length, y.length));
    }

    /**
     * A first-order response {@code y(t) = finalValue + (initialValue - finalValue) * exp(-t / tau)}, with the root mean
     * square residual of the fit.
     */
    public static final class FirstOrder {
        public final double finalValue;
        public final double initialValue;
        public final double tau;
        public final double rms;

        FirstOrder(double finalValue, double initialValue, double tau, double rms) {
            this.finalValue = finalValue;
            this.initialValue = initialValue;
            this.tau = tau;
            this.rms = rms;
        }

        public double at(double t) {
            return finalValue + (initialValue - finalValue) * StrictMath.exp(-t / tau);
        }
    }

    /**
     * Fits a first-order response to the first {@code n} points ({@code t} ascending from about 0). For each trial
     * {@code tau} the two linear terms are solved exactly by least squares; {@code tau} itself is found by a log-spaced
     * scan over {@code [span / 1000, span * 10]} and a golden-section refinement. At least 3 points over a positive span.
     */
    public static FirstOrder fitFirstOrder(double[] t, double[] y, int n) {
        if (n < 3) {
            throw new IllegalArgumentException("a first-order fit needs 3 points, got " + n);
        }
        double span = t[n - 1] - t[0];
        if (!(span > 0)) {
            throw new IllegalArgumentException("a first-order fit needs a positive time span");
        }
        double lo = StrictMath.log(span / 1000);
        double hi = StrictMath.log(span * 10);
        int steps = 60;
        double bestLog = lo;
        double best = Double.POSITIVE_INFINITY;
        for (int k = 0; k <= steps; k++) {
            double lt = lo + (hi - lo) * k / steps;
            double e = sse(t, y, n, StrictMath.exp(lt), null);
            if (e < best) {
                best = e;
                bestLog = lt;
            }
        }
        double step = (hi - lo) / steps;
        double a = bestLog - step;
        double b = bestLog + step;
        double g = (Math.sqrt(5) - 1) / 2;
        double c = b - g * (b - a);
        double d = a + g * (b - a);
        double fc = sse(t, y, n, StrictMath.exp(c), null);
        double fd = sse(t, y, n, StrictMath.exp(d), null);
        for (int k = 0; k < 80; k++) {
            if (fc < fd) {
                b = d;
                d = c;
                fd = fc;
                c = b - g * (b - a);
                fc = sse(t, y, n, StrictMath.exp(c), null);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + g * (b - a);
                fd = sse(t, y, n, StrictMath.exp(d), null);
            }
        }
        double tau = StrictMath.exp((a + b) / 2);
        double[] coef = new double[2];
        double e = sse(t, y, n, tau, coef);
        return new FirstOrder(coef[0], coef[0] + coef[1], tau, Math.sqrt(e / n));
    }

    public static FirstOrder fitFirstOrder(double[] t, double[] y) {
        return fitFirstOrder(t, y, Math.min(t.length, y.length));
    }

    /** Sum of squared residuals of the best {@code c0 + c1 * exp(-(t - t0) / tau)}; fills {c0, c1 at t = 0} if asked. */
    private static double sse(double[] t, double[] y, int n, double tau, double[] coef) {
        double s1 = 0;
        double se = 0;
        double see = 0;
        double sy = 0;
        double sey = 0;
        for (int i = 0; i < n; i++) {
            double e = StrictMath.exp(-t[i] / tau);
            s1 += 1;
            se += e;
            see += e * e;
            sy += y[i];
            sey += e * y[i];
        }
        double det = s1 * see - se * se;
        double c0;
        double c1;
        if (Math.abs(det) < 1e-300) {
            c0 = sy / s1;
            c1 = 0;
        } else {
            c0 = (sy * see - se * sey) / det;
            c1 = (s1 * sey - se * sy) / det;
        }
        double sum = 0;
        for (int i = 0; i < n; i++) {
            double r = y[i] - (c0 + c1 * StrictMath.exp(-t[i] / tau));
            sum += r * r;
        }
        if (coef != null) {
            coef[0] = c0;
            coef[1] = c1;
        }
        return sum;
    }
}
