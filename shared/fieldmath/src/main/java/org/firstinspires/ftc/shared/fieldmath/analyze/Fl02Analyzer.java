package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.Arrays;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;
import org.firstinspires.ftc.shared.fieldmath.Stats;

/**
 * FL-02 Loop Histogram (and FL-02 First Two Seconds) to {@code loopPeriodMs} (M2-PLAN.md 3.3, 3.4, 5.1). Card rows
 * {@code mix,variant,loop,tNs,periodNs,gcCountDelta,gcBlockMsDelta,workerNs,pathNs}; {@code mix} is {@code EMPTY},
 * {@code QUIET}, or {@code BUSY} (any case) with {@code variant} {@code laptop} or {@code competition}, or
 * {@code FIRST2S} ({@link CardFormat#FL02_MIX_FIRST_TWO_S}) with {@code variant} {@code warm} or {@code cold}.
 * {@code tNs} is the loop's start, {@code periodNs} its period (0 on each run's first row, {@code loop} 0, which only
 * starts the clock and is left out); {@code workerNs} and {@code pathNs} are 0 or empty unless the worker finished a plan or
 * a pathfinder call in that loop. Header keys {@code mainCgroup}, {@code workerCgroup}, {@code mainPriority},
 * {@code workerPriority} give the thread facts.
 * <ul>
 *   <li>Per mix and variant: a Dist of the periods (1 ms bins).</li>
 *   <li>{@code floorMs}: the EMPTY p50 of the loop variant ({@code competition}, the match loop, when FL-02 ran it,
 *   else {@code laptop}).</li>
 *   <li>{@code spikes}: the loop variant's QUIET loops over its p50 + {@link #SPIKE_THRESHOLD_MS} [est]: the rate per
 *   loop and a Dist of the size over the p50. The floor, the spikes, and the sim's QUIET histogram
 *   ({@code IoCostTable}) all come from one variant (M2 review M1).</li>
 *   <li>{@code gc}: one pause per GC (the loop's blocking time over its GC count) and the loops over
 *   {@link #OVERRUN_MS} that start within {@link #GC_NEAR_MS} of a GC loop.</li>
 *   <li>{@code worker}: the plan and pathfinder times. {@code threads}: the header facts. {@code firstTwoS}: warm and
 *   cold.</li>
 * </ul>
 */
public final class Fl02Analyzer extends CardAnalyzer {
    /** A spike is a QUIET loop this far over its p50 [est]. */
    public static final double SPIKE_THRESHOLD_MS = 8.0;
    /** An overrun is a loop over this period (TEST-PLAN.md 8.4 FL-02). */
    public static final double OVERRUN_MS = 40.0;
    /** "Near a GC": the overrun starts within this of a loop that saw a GC. */
    public static final double GC_NEAR_MS = 50.0;
    public static final String FIRST_TWO_S_MIX = CardFormat.FL02_MIX_FIRST_TWO_S;

    @Override
    public String card() {
        return "FL-02";
    }

    @Override
    public String section() {
        return FieldLabKeys.LOOP_PERIOD;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        Groups periods = new Groups();
        Groups first = new Groups();
        Groups quietT = new Groups();
        Samples gcPause = new Samples();
        Samples gcTimes = new Samples();
        Samples overrunTimes = new Samples();
        Samples plan = new Samples();
        Samples path = new Samples();
        String[] threadKeys = {Loop.MAIN_CGROUP, Loop.WORKER_CGROUP, Loop.MAIN_PRIORITY, Loop.WORKER_PRIORITY};
        String[] threads = new String[threadKeys.length];
        long samples = 0;
        double tBase = 0;
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            for (int k = 0; k < threadKeys.length; k++) {
                String v = t.header(threadKeys[k]);
                if (v != null && !v.isEmpty() && !v.equals(NO_THREAD) && !v.equals(UNKNOWN)) {
                    if (threads[k] != null && !threads[k].equals(v)) {
                        c.warn("%s: %s '%s' differs from '%s' in an earlier file; kept the first", run.name,
                                threadKeys[k], v, threads[k]);
                    } else {
                        threads[k] = v;
                    }
                }
            }
            // Each file's clock is its own: offset its times so GC nearness never matches across files.
            double fileMax = tBase;
            for (int r = 0; r < t.rowCount(); r++) {
                String mix = t.cell(r, "mix").toUpperCase(Locale.ROOT);
                String variant = t.cell(r, "variant");
                double ms = t.longAt(r, "periodNs") / 1e6;
                double tMs = tBase + t.longAt(r, "tNs") / 1e6;
                fileMax = Math.max(fileMax, tMs + ms);
                if (t.longAt(r, "periodNs") <= 0) {
                    continue; // a run's first loop: no period yet
                }
                samples++;
                if (mix.equals(FIRST_TWO_S_MIX)) {
                    if (!variant.equals(Loop.WARM) && !variant.equals(Loop.COLD)) {
                        c.warn("%s: first-two-seconds variant '%s' is not warm or cold; ignored", run.name, variant);
                        continue;
                    }
                    first.add(variant, ms);
                    continue;
                }
                String key = mix.toLowerCase(Locale.ROOT);
                if (!Arrays.asList(Loop.MIXES).contains(key) || !Arrays.asList(Loop.VARIANTS).contains(variant)) {
                    c.warn("%s: mix '%s' variant '%s' unknown; ignored", run.name, mix, variant);
                    continue;
                }
                periods.add(key + "/" + variant, ms);
                if (key.equals(Loop.QUIET)) {
                    quietT.add(variant, ms);
                }
                long gcCount = num(t, r, "gcCountDelta");
                if (gcCount > 0) {
                    double block = t.doubleAt(r, "gcBlockMsDelta");
                    for (long g = 0; g < gcCount; g++) {
                        gcPause.add(Double.isNaN(block) ? 0 : block / gcCount);
                    }
                    gcTimes.add(tMs);
                }
                if (ms > OVERRUN_MS) {
                    overrunTimes.add(tMs);
                }
                long w = num(t, r, "workerNs");
                if (w > 0) {
                    plan.add(w / 1e6);
                }
                long p = num(t, r, "pathNs");
                if (p > 0) {
                    path.add(p / 1e6);
                }
            }
            tBase = fileMax + 10 * GC_NEAR_MS;
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        for (String mix : Loop.MIXES) {
            Map<String, Object> m = obj();
            for (String v : Loop.VARIANTS) {
                Samples s = periods.map.get(mix + "/" + v);
                if (s != null) {
                    put(m, v, dist(c, mix + "." + v, s, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
                }
            }
            if (!m.isEmpty()) {
                out.put(mix, m);
            }
        }
        String floorVariant = Loop.COMPETITION;
        Samples floor = periods.map.get(Loop.EMPTY + "/" + Loop.COMPETITION);
        if (floor == null) {
            floorVariant = Loop.LAPTOP;
            floor = periods.map.get(Loop.EMPTY + "/" + Loop.LAPTOP);
        }
        if (floor != null) {
            double f = p50(floor);
            out.put(Loop.FLOOR_MS, org.firstinspires.ftc.shared.fieldmath.FieldLabJson.ms(f));
            c.say("floorMs: %s (EMPTY %s p50)", fmt(f), floorVariant);
        } else {
            c.say("floorMs: no EMPTY run (the sim keeps floor 0 [est])");
        }
        if (!quietT.map.isEmpty()) {
            long loops = 0;
            Samples size = new Samples();
            String spikeVariant = quietT.map.containsKey(Loop.COMPETITION) ? Loop.COMPETITION : Loop.LAPTOP;
            Samples s = quietT.map.get(spikeVariant);
            if (s != null) {
                double p50 = p50(s);
                for (int i = 0; i < s.n; i++) {
                    if (s.values[i] > p50 + SPIKE_THRESHOLD_MS) {
                        size.add(s.values[i] - p50);
                    }
                }
                loops += s.n;
            }
            Map<String, Object> sp = obj();
            sp.put(Loop.SPIKE_THRESHOLD_MS, org.firstinspires.ftc.shared.fieldmath.FieldLabJson.ms(SPIKE_THRESHOLD_MS));
            sp.put(Loop.SPIKE_RATE_PER_LOOP, org.firstinspires.ftc.shared.fieldmath.FieldLabJson.ratio(
                    (double) size.n / loops));
            put(sp, Loop.SPIKE_SIZE_MS, dist(c, Loop.SPIKES + "." + Loop.SPIKE_SIZE_MS, size,
                    FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
            c.say("spikes: %d of %d QUIET %s loops over p50 + %s ms (rate %s)", size.n, loops, spikeVariant,
                    fmt(SPIKE_THRESHOLD_MS), fmt((double) size.n / loops));
            out.put(Loop.SPIKES, sp);
        }
        if (gcPause.n > 0 || overrunTimes.n > 0) {
            Map<String, Object> gc = obj();
            put(gc, Loop.GC_PAUSE_MS, dist(c, Loop.GC + "." + Loop.GC_PAUSE_MS, gcPause, FieldLabKeys.LOOP_BIN_MS,
                    FieldLabKeys.LOOP_BINS));
            double[] g = gcTimes.toArray();
            Arrays.sort(g);
            int near = 0;
            for (int i = 0; i < overrunTimes.n; i++) {
                if (nearAny(g, overrunTimes.values[i], GC_NEAR_MS)) {
                    near++;
                }
            }
            gc.put(Loop.GC_OVERRUNS_NEAR, org.firstinspires.ftc.shared.fieldmath.FieldLabJson.count(near));
            c.say("gc: %d pauses; %d of %d loops over %s ms within %s ms of a GC", gcPause.n, near, overrunTimes.n,
                    fmt(OVERRUN_MS), fmt(GC_NEAR_MS));
            out.put(Loop.GC, gc);
        }
        if (plan.n > 0 || path.n > 0) {
            Map<String, Object> w = obj();
            put(w, Loop.WORKER_PLAN_MS, dist(c, Loop.WORKER + "." + Loop.WORKER_PLAN_MS, plan,
                    FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
            put(w, Loop.WORKER_PATHFINDER_MS, dist(c, Loop.WORKER + "." + Loop.WORKER_PATHFINDER_MS, path,
                    FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
            out.put(Loop.WORKER, w);
        }
        Map<String, Object> th = obj();
        for (int k = 0; k < threadKeys.length; k++) {
            if (threads[k] == null) {
                continue;
            }
            if (threadKeys[k].endsWith("Priority")) {
                Long nice = nicePriority(threads[k]);
                if (nice != null) {
                    th.put(threadKeys[k], new java.math.BigDecimal(nice));
                } else {
                    c.warn("%s '%s' is not a whole number; left out", threadKeys[k], threads[k]);
                }
            } else {
                th.put(threadKeys[k], threads[k]);
            }
        }
        if (!th.isEmpty()) {
            out.put(Loop.THREADS, th);
        }
        if (!first.map.isEmpty()) {
            Map<String, Object> f = obj();
            for (String v : new String[]{Loop.WARM, Loop.COLD}) {
                if (first.map.containsKey(v)) {
                    put(f, v, dist(c, Loop.FIRST_TWO_S + "." + v, first.get(v), FieldLabKeys.LOOP_BIN_MS,
                            FieldLabKeys.LOOP_BINS));
                }
            }
            out.put(Loop.FIRST_TWO_S, f);
        }
        return out;
    }

    /** A header value for a thread that did not run (FL-02 First Two Seconds has no worker). */
    static final String NO_THREAD = "none";
    /** A header value the hub could not read. */
    static final String UNKNOWN = "?";

    /**
     * The Linux priority from a header value: a whole number, or FIELDLAB's {@code nice <n> java <p>} form (the nice
     * value counts); null when neither.
     */
    static Long nicePriority(String v) {
        String s = v.trim();
        if (s.startsWith("nice ")) {
            s = s.substring(5).trim().split("\\s+", 2)[0];
        }
        try {
            return Long.parseLong(s);
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static long num(CsvTable t, int r, String col) {
        if (!t.hasColumn(col)) {
            return 0;
        }
        String s = t.cell(r, col);
        return s.isEmpty() ? 0 : (long) Double.parseDouble(s);
    }

    static double p50(Samples s) {
        double[] v = s.toArray();
        Arrays.sort(v);
        return Stats.nearestRankSorted(v, v.length, 0.5);
    }

    private static boolean nearAny(double[] sorted, double x, double within) {
        int i = Arrays.binarySearch(sorted, x);
        if (i >= 0) {
            return true;
        }
        int ins = -i - 1;
        return (ins < sorted.length && sorted[ins] - x <= within) || (ins > 0 && x - sorted[ins - 1] <= within);
    }
}
