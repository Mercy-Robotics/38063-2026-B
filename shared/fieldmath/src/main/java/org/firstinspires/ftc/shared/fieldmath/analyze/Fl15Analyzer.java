package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.Arrays;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Sd;

/**
 * FL-15 SD Stall to {@code sdStall} (M2-PLAN.md 3.3, 3.4; TEST-PLAN.md 8.4 FL-15). Card rows
 * {@code card,i,tNs,bytes,writeNs,fsyncNs}: {@code card} is the storage case ({@code good} or {@code slow}), one row per
 * record write ({@code fsyncNs} 0 or empty unless that write was followed by the 1 s {@code fsync}). Both record sizes
 * are pooled per case. Per case: {@code writeMs} and {@code fsyncMs} Dists (1 ms bins), {@code longestMs} (the longest
 * write or fsync), and {@code stallsPerMin} (writes or fsyncs over {@link #STALL_MS} per minute of run time).
 */
public final class Fl15Analyzer extends CardAnalyzer {
    /** A stall is a write or fsync over this (TEST-PLAN.md 8.4 FL-15). */
    public static final double STALL_MS = 20.0;

    @Override
    public String card() {
        return "FL-15";
    }

    @Override
    public String section() {
        return FieldLabKeys.SD_STALL;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        Groups write = new Groups();
        Groups fsync = new Groups();
        double[] stalls = new double[2];
        double[] minutes = new double[2];
        long samples = 0;
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            String dropped = t.header(CardFormat.H_RECORDS_DROPPED);
            if (dropped != null && !dropped.isEmpty() && !dropped.equals("0")) {
                c.warn("%s: the writer's ring dropped %s records: a stall outlasted the ring (longestMs is a lower "
                        + "bound)", run.name, dropped);
            }
            long[] first = {Long.MAX_VALUE, Long.MAX_VALUE};
            long[] last = {Long.MIN_VALUE, Long.MIN_VALUE};
            for (int r = 0; r < t.rowCount(); r++) {
                String cs = t.cell(r, "card");
                int k = Arrays.asList(Sd.CASES).indexOf(cs);
                if (k < 0) {
                    c.warn("%s: storage case '%s' is not good or slow; ignored", run.name, cs);
                    continue;
                }
                long tNs = t.longAt(r, "tNs");
                first[k] = Math.min(first[k], tNs);
                last[k] = Math.max(last[k], tNs);
                double w = t.longAt(r, "writeNs") / 1e6;
                write.add(cs, w);
                if (w > STALL_MS) {
                    stalls[k]++;
                }
                String f = t.cell(r, "fsyncNs");
                if (!f.isEmpty() && Long.parseLong(f) > 0) {
                    double fm = Long.parseLong(f) / 1e6;
                    fsync.add(cs, fm);
                    if (fm > STALL_MS) {
                        stalls[k]++;
                    }
                }
                samples++;
            }
            for (int k = 0; k < 2; k++) {
                if (last[k] > first[k]) {
                    minutes[k] += (last[k] - first[k]) / 60e9;
                }
            }
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        for (int k = 0; k < 2; k++) {
            String cs = Sd.CASES[k];
            Samples w = write.map.get(cs);
            if (w == null) {
                if (k == 1) {
                    c.say("slow: not run (only if the team ever logs to other storage)");
                }
                continue;
            }
            Map<String, Object> m = obj();
            put(m, Sd.WRITE_MS, dist(c, cs + ".writeMs", w, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
            Samples f = fsync.map.get(cs);
            double longest = max(w);
            if (f != null) {
                put(m, Sd.FSYNC_MS, dist(c, cs + ".fsyncMs", f, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS));
                longest = Math.max(longest, max(f));
            }
            m.put(Sd.LONGEST_MS, FieldLabJson.ms(longest));
            if (minutes[k] > 0) {
                m.put(Sd.STALLS_PER_MIN, FieldLabJson.ratio(stalls[k] / minutes[k]));
            }
            c.say("%s: longest %s ms, %d stalls over %s ms in %s min", cs, fmt(longest), (long) stalls[k],
                    fmt(STALL_MS), fmt(minutes[k]));
            out.put(cs, m);
        }
        return out;
    }

    private static double max(Samples s) {
        double m = 0;
        for (int i = 0; i < s.n; i++) {
            m = Math.max(m, s.values[i]);
        }
        return m;
    }
}
