package org.firstinspires.ftc.shared.fieldmath;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The record every FieldLab timing value uses (M2-PLAN.md 3.1, 3.3): {@code n}, {@code p50}, {@code p95}, {@code p99},
 * {@code max}, {@code mean}, {@code binWidth}, and {@code bins} (counts in fixed bins from 0; a value below 0 counts in bin
 * 0 and the last bin also holds every longer value, the {@code LoopTimer} rule). Percentiles are exact nearest-rank
 * values of the samples ({@link Stats#nearestRankSorted}). Units are the key's (ms for timings, mm for {@code tapeCheckMm}).
 * Immutable; the bins array is copied in and out.
 */
public final class Distribution {
    /** JSON key names of a distribution object, in the order the writer emits them. */
    public static final String N = "n";
    public static final String P50 = "p50";
    public static final String P95 = "p95";
    public static final String P99 = "p99";
    public static final String MAX = "max";
    public static final String MEAN = "mean";
    public static final String BIN_WIDTH = "binWidth";
    public static final String BINS = "bins";

    public final long n;
    public final double p50;
    public final double p95;
    public final double p99;
    public final double max;
    public final double mean;
    public final double binWidth;
    private final long[] bins;
    private final long binTotal;

    public Distribution(long n, double p50, double p95, double p99, double max, double mean, double binWidth,
            long[] bins) {
        this.n = n;
        this.p50 = p50;
        this.p95 = p95;
        this.p99 = p99;
        this.max = max;
        this.mean = mean;
        this.binWidth = binWidth;
        this.bins = bins == null ? new long[0] : bins.clone();
        long t = 0;
        for (long c : this.bins) {
            t += c;
        }
        this.binTotal = t;
    }

    /** Builds a distribution from samples (any order; the array is not changed). */
    public static Distribution fromSamples(double[] samples, double binWidth, int binCount) {
        return fromSamples(samples, samples.length, binWidth, binCount);
    }

    /** Builds a distribution from the first {@code count} samples. */
    public static Distribution fromSamples(double[] samples, int count, double binWidth, int binCount) {
        if (!(binWidth > 0) || binCount < 1) {
            throw new IllegalArgumentException("bins need a positive width and count");
        }
        long[] bins = new long[binCount];
        if (count <= 0) {
            return new Distribution(0, 0, 0, 0, 0, 0, binWidth, bins);
        }
        double[] s = Arrays.copyOf(samples, count);
        Arrays.sort(s);
        Stats.histogram(s, count, binWidth, bins);
        return new Distribution(count, Stats.nearestRankSorted(s, count, 0.50), Stats.nearestRankSorted(s, count, 0.95),
                Stats.nearestRankSorted(s, count, 0.99), s[count - 1], Stats.mean(s, count), binWidth, bins);
    }

    public int binCount() {
        return bins.length;
    }

    public long bin(int i) {
        return bins[i];
    }

    /** A copy of the bin counts. */
    public long[] bins() {
        return bins.clone();
    }

    /**
     * True when the record is usable: at least one sample, a positive bin width, bins that sum to {@code n}, and
     * {@code 0 <= p50 <= p95 <= p99 <= max} with a mean in {@code [0, max]}, all finite.
     */
    public boolean isValid() {
        return n > 0 && binWidth > 0 && bins.length > 0 && binTotal == n && finite(p50) && finite(p95) && finite(p99)
                && finite(max) && finite(mean) && p50 >= 0 && p50 <= p95 && p95 <= p99 && p99 <= max && mean >= 0
                && mean <= max;
    }

    /**
     * Inverse CDF over the bins for the sim: {@code u} in [0, 1) picks a bin by its count, then a point uniform inside
     * it. The last bin runs from its lower edge to {@link #max} (at least one bin width). NaN when there are no samples.
     * Allocation-free.
     */
    public double sample(double u) {
        if (binTotal <= 0) {
            return Double.NaN;
        }
        if (!(u > 0)) {
            u = 0;
        }
        if (u >= 1) {
            u = 1.0 - 0x1.0p-53; // the largest double below 1
        }
        double target = u * binTotal;
        long cum = 0;
        int last = bins.length - 1;
        for (int b = 0; b <= last; b++) {
            long c = bins[b];
            if (c > 0 && target < cum + c) {
                double frac = (target - cum) / c;
                double lo = b * binWidth;
                double hi = b == last ? Math.max(lo + binWidth, max) : lo + binWidth;
                return lo + frac * (hi - lo);
            }
            cum += c;
        }
        return Math.max(last * binWidth, max);
    }

    /**
     * The JSON object (insertion order {@code n, p50, p95, p99, max, mean, binWidth, bins}); values rounded by
     * {@link FieldLabJson#ms} (3 significant digits, G17), the bin width written exactly.
     */
    public Map<String, Object> toJson() {
        Map<String, Object> o = new LinkedHashMap<String, Object>();
        o.put(N, BigDecimal.valueOf(n));
        o.put(P50, FieldLabJson.ms(p50));
        o.put(P95, FieldLabJson.ms(p95));
        o.put(P99, FieldLabJson.ms(p99));
        o.put(MAX, FieldLabJson.ms(max));
        o.put(MEAN, FieldLabJson.ms(mean));
        o.put(BIN_WIDTH, FieldLabJson.exact(binWidth));
        List<Object> b = new ArrayList<Object>(bins.length);
        for (long c : bins) {
            b.add(BigDecimal.valueOf(c));
        }
        o.put(BINS, b);
        return o;
    }

    /** True when a JSON value has the distribution shape (every key present; numbers and a number list). */
    public static boolean isDistributionJson(Object v) {
        if (!(v instanceof Map)) {
            return false;
        }
        Map<?, ?> m = (Map<?, ?>) v;
        for (String k : new String[]{N, P50, P95, P99, MAX, MEAN, BIN_WIDTH}) {
            if (!(m.get(k) instanceof BigDecimal)) {
                return false;
            }
        }
        if (!(m.get(BINS) instanceof List)) {
            return false;
        }
        for (Object c : (List<?>) m.get(BINS)) {
            if (!(c instanceof BigDecimal)) {
                return false;
            }
        }
        return true;
    }

    /** Reads a distribution object; throws IllegalArgumentException when the shape is wrong. */
    public static Distribution fromJson(Object v) {
        if (!isDistributionJson(v)) {
            throw new IllegalArgumentException("not a distribution object: " + v);
        }
        Map<?, ?> m = (Map<?, ?>) v;
        List<?> bl = (List<?>) m.get(BINS);
        long[] bins = new long[bl.size()];
        for (int i = 0; i < bins.length; i++) {
            bins[i] = ((BigDecimal) bl.get(i)).longValueExact();
        }
        return new Distribution(num(m, N).longValueExact(), num(m, P50).doubleValue(), num(m, P95).doubleValue(),
                num(m, P99).doubleValue(), num(m, MAX).doubleValue(), num(m, MEAN).doubleValue(),
                num(m, BIN_WIDTH).doubleValue(), bins);
    }

    private static BigDecimal num(Map<?, ?> m, String k) {
        return (BigDecimal) m.get(k);
    }

    private static boolean finite(double x) {
        return !Double.isNaN(x) && !Double.isInfinite(x);
    }

    @Override
    public String toString() {
        return "Distribution(n=" + n + ", p50=" + p50 + ", p95=" + p95 + ", p99=" + p99 + ", max=" + max + ", mean="
                + mean + ", binWidth=" + binWidth + ", bins=" + bins.length + ")";
    }
}
