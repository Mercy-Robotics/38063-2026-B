package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.Distribution;

/**
 * One card's analysis (M2-PLAN.md 5.1): card files in, one {@code fieldlab.json} section's values out (without
 * {@code meta}, which {@link FieldLabAnalyze} adds). Pure Java.
 */
public abstract class CardAnalyzer {
    /** The card id, for example {@code FL-01}. */
    public abstract String card();

    /** The section it writes ({@code FieldLabKeys}). */
    public abstract String section();

    /** Builds the section values from the context's card files; adds warnings and report lines to the context. */
    public abstract Map<String, Object> analyze(Context c);

    /** Laptop files the card also reads (FL-10's tape sheet); none by default. */
    public String[] extraFiles() {
        return new String[0];
    }

    /** What an analyzer works from and reports into. */
    public static final class Context {
        /** The card files, sorted by name. */
        public final List<CardRun> runs;
        /** The extra laptop files by name (absent ones are missing from the map). */
        public final Map<String, CardRun> extras;
        /** The section now in fieldlab.json, or null. */
        public final Map<String, Object> existing;
        public final List<String> warnings = new ArrayList<String>();
        public final List<String> report = new ArrayList<String>();
        /** The sample count for {@code meta.samples}. */
        public long samples;

        public Context(List<CardRun> runs, Map<String, CardRun> extras, Map<String, Object> existing) {
            this.runs = Collections.unmodifiableList(new ArrayList<CardRun>(runs));
            this.extras = extras == null ? Collections.<String, CardRun>emptyMap() : extras;
            this.existing = existing;
        }

        public void warn(String format, Object... args) {
            warnings.add(String.format(Locale.ROOT, format, args));
        }

        public void say(String format, Object... args) {
            report.add(String.format(Locale.ROOT, format, args));
        }

        /** A report line for a distribution: "path: n N, p50 X, p95 Y". */
        public void sayDist(String path, Distribution d) {
            say("%s: n %d, p50 %s, p95 %s, max %s", path, d.n, fmt(d.p50), fmt(d.p95), fmt(d.max));
        }
    }

    // ------------------------------------------------------------------------------------------------------ helpers

    static Map<String, Object> obj() {
        return new LinkedHashMap<String, Object>();
    }

    /** A distribution JSON object from samples, or null for none. */
    static Map<String, Object> dist(Context c, String path, double[] samples, int n, double binWidth, int bins) {
        if (n <= 0) {
            return null;
        }
        Distribution d = Distribution.fromSamples(samples, n, binWidth, bins);
        c.sayDist(path, d);
        return d.toJson();
    }

    static Map<String, Object> dist(Context c, String path, Samples s, double binWidth, int bins) {
        return dist(c, path, s.values, s.n, binWidth, bins);
    }

    /** Puts a value unless it is null. */
    static void put(Map<String, Object> m, String key, Object v) {
        if (v != null) {
            m.put(key, v);
        }
    }

    /** The p50 of a stored distribution object, or NaN. */
    static double storedP50(Object v) {
        if (v instanceof Map && ((Map<?, ?>) v).get(Distribution.P50) instanceof BigDecimal) {
            return ((BigDecimal) ((Map<?, ?>) v).get(Distribution.P50)).doubleValue();
        }
        return Double.NaN;
    }

    /** Warns when a new p50 differs from the stored one by over {@code limitPct} percent. */
    static void compareP50(Context c, String what, double oldP50, double newP50, double limitPct, String against) {
        if (Double.isNaN(oldP50) || Double.isNaN(newP50) || oldP50 == 0) {
            return;
        }
        double pct = (newP50 - oldP50) / Math.abs(oldP50) * 100;
        if (Math.abs(pct) > limitPct) {
            c.warn("%s: p50 %s ms against %s ms %s (%s%%, over %s%%): re-run on another day", what, fmt(newP50),
                    fmt(oldP50), against, fmt(pct), fmt(limitPct));
        }
    }

    static String fmt(double x) {
        if (Double.isNaN(x)) {
            return "NaN";
        }
        return new BigDecimal(x).round(new java.math.MathContext(3)).stripTrailingZeros().toPlainString();
    }

    static boolean truthy(String s) {
        String v = s.trim().toLowerCase(Locale.ROOT);
        if (v.equals("true") || v.equals("1") || v.equals("yes")) {
            return true;
        }
        if (v.equals("false") || v.equals("0") || v.equals("no")) {
            return false;
        }
        throw new IllegalArgumentException("not a yes/no value: '" + s + "'");
    }

    /** A growable primitive sample buffer (laptop side, so allocation is fine). */
    static final class Samples {
        double[] values = new double[64];
        int n;

        void add(double v) {
            if (n == values.length) {
                values = java.util.Arrays.copyOf(values, n * 2);
            }
            values[n++] = v;
        }

        double[] toArray() {
            return java.util.Arrays.copyOf(values, n);
        }
    }

    /** Samples by key, in first-seen order. */
    static final class Groups {
        final Map<String, Samples> map = new LinkedHashMap<String, Samples>();

        Samples get(String key) {
            Samples s = map.get(key);
            if (s == null) {
                s = new Samples();
                map.put(key, s);
            }
            return s;
        }

        void add(String key, double v) {
            get(key).add(v);
        }
    }
}
