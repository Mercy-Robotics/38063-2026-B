package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.TreeMap;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;

/**
 * FL-01 Hub Costs to {@code txCostsMs} (M2-PLAN.md 3.3, 3.4, 5.1). Card rows {@code section,kind,i,ns,note}:
 * <ul>
 *   <li>{@code cost}: {@code kind} is a {@link Tx#KINDS} key, {@code ns} one timed call: a Dist per kind (cost bins).</li>
 *   <li>{@code rev2mGap}: {@code kind} is {@code back2back}, {@code gap20}, {@code gap33}, or {@code gap50}: the SDK
 *   {@code getDistance} times (cost bins).</li>
 *   <li>{@code ehTimeout}: {@code kind} {@code bulk}, {@code setPower}, {@code reconnect} with {@code ns} (slow bins),
 *   or {@code sideThreadStallsCH} with {@code note} true or false.</li>
 *   <li>{@code i2cFail}: {@code kind} {@code pinpoint}, {@code colorV3}, {@code rev2m}; {@code ns} the failed read,
 *   {@code note} how the SDK reported it ({@code exception}, {@code zeros}, {@code stale}, {@code changed}; the
 *   first word counts).</li>
 *   <li>{@code flag}: {@code kind} {@code overCurrentBitInBulk} with {@code note} true or false, or {@code rev2mNote}
 *   with {@code note} the reason the register path could not be timed.</li>
 * </ul>
 * FIELDLAB's row conventions ({@link CardFormat}): {@code i} = -1 rows (a missing device, a stopped step) are not
 * samples; a {@code cost} or {@code rev2mGap} row with a note is a failed call (counted, left out of the times); the
 * {@code ehTimeout}/{@code bulk} rows noted {@code ok} still answered and are left out; the
 * {@link CardFormat#FL01_CONTEXT_KINDS} are reported, never stored; {@code rev2mNote} is stored only when the register
 * kinds were not timed.
 * Every file in the folders is pooled (FL-01 runs on two days). Warns when one day's p50 of a kind differs from another
 * day's, or from the section already in {@code fieldlab.json}, by over {@link #REPEAT_LIMIT_PCT} [est] (the two-day
 * repeat).
 */
public final class Fl01Analyzer extends CardAnalyzer {
    /** The two-day repeat limit on a kind's p50 (TEST-PLAN.md 8.4 FL-01 accept) [est]. */
    public static final double REPEAT_LIMIT_PCT = 20.0;

    @Override
    public String card() {
        return "FL-01";
    }

    @Override
    public String section() {
        return FieldLabKeys.TX_COSTS;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        Groups cost = new Groups();
        Map<String, Groups> costByDay = new TreeMap<String, Groups>();
        Groups gaps = new Groups();
        Groups eh = new Groups();
        Boolean sideStall = null;
        Groups fail = new Groups();
        Map<String, Map<String, Integer>> reported = new LinkedHashMap<String, Map<String, Integer>>();
        Boolean overCurrent = null;
        String rev2mNote = null;
        Groups failedCalls = new Groups();
        Groups context = new Groups();
        long samples = 0;
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            Groups day = costByDay.get(run.day());
            if (day == null) {
                day = new Groups();
                costByDay.put(run.day(), day);
            }
            for (int r = 0; r < t.rowCount(); r++) {
                String section = t.cell(r, "section");
                String kind = t.cell(r, "kind");
                String note = t.cell(r, "note");
                if (t.longAt(r, "i") == CardFormat.FL01_NOT_A_SAMPLE) {
                    // A missing device or a step that stopped (FIELDLAB's row convention): no sample.
                    c.say("%s: %s/%s not measured: %s", run.name, section, kind, note);
                    continue;
                }
                if (Arrays.asList(CardFormat.FL01_CONTEXT_KINDS).contains(kind)) {
                    context.add(kind, t.longAt(r, "ns") / 1e6);
                    continue;
                }
                if (section.equals(CardFormat.FL01_COST)) {
                    if (!Arrays.asList(Tx.KINDS).contains(kind)) {
                        c.warn("%s: unknown cost kind '%s' ignored", run.name, kind);
                        continue;
                    }
                    if (!note.isEmpty()) {
                        failedCalls.add(kind, 1);
                        continue;
                    }
                    double ms = t.longAt(r, "ns") / 1e6;
                    cost.add(kind, ms);
                    day.add(kind, ms);
                    samples++;
                } else if (section.equals(CardFormat.FL01_REV2M_GAP)) {
                    if (!Arrays.asList(Tx.REV2M_GAPS).contains(kind)) {
                        c.warn("%s: unknown rev2mGap kind '%s' ignored", run.name, kind);
                        continue;
                    }
                    if (!note.isEmpty()) {
                        failedCalls.add(Tx.REV2M_GET_DISTANCE + "." + kind, 1);
                        continue;
                    }
                    gaps.add(kind, t.longAt(r, "ns") / 1e6);
                    samples++;
                } else if (section.equals(CardFormat.FL01_EH_TIMEOUT)) {
                    if (kind.equals(Tx.EH_SIDE_THREAD_STALLS_CH)) {
                        boolean v = truthy(note);
                        if (sideStall != null && sideStall != v) {
                            c.warn("%s: sideThreadStallsCH differs between runs; recorded true", run.name);
                            v = true;
                        }
                        sideStall = v;
                    } else if (kind.equals(Tx.EH_BULK)) {
                        // Only the failing reads time the timeout; reads that still answered are context.
                        if (note.equals(CardFormat.FL01_EH_OK)) {
                            context.add(kind + " " + CardFormat.FL01_EH_OK, t.longAt(r, "ns") / 1e6);
                            continue;
                        }
                        eh.add(kind, t.longAt(r, "ns") / 1e6);
                        samples++;
                    } else if (kind.equals(Tx.EH_SET_POWER) || kind.equals(Tx.EH_RECONNECT)) {
                        eh.add(kind, t.longAt(r, "ns") / 1e6);
                        samples++;
                    } else {
                        c.warn("%s: unknown ehTimeout kind '%s' ignored", run.name, kind);
                    }
                } else if (section.equals(CardFormat.FL01_I2C_FAIL)) {
                    if (!Arrays.asList(Tx.FAIL_DEVICES).contains(kind)) {
                        c.warn("%s: unknown i2cFail device '%s' ignored", run.name, kind);
                        continue;
                    }
                    // FIELDLAB writes "exception <Type>": the first word is the answer.
                    String how = note.trim().split("\\s+", 2)[0];
                    if (!Arrays.asList(Tx.REPORTED).contains(how)) {
                        c.warn("%s: i2cFail %s reported '%s' is not exception, zeros, stale, or changed; ignored",
                                run.name, kind, note);
                        continue;
                    }
                    fail.add(kind, t.longAt(r, "ns") / 1e6);
                    Map<String, Integer> counts = reported.get(kind);
                    if (counts == null) {
                        counts = new LinkedHashMap<String, Integer>();
                        reported.put(kind, counts);
                    }
                    counts.put(how, counts.containsKey(how) ? counts.get(how) + 1 : 1);
                    samples++;
                } else if (section.equals(CardFormat.FL01_FLAG)) {
                    if (kind.equals(Tx.OVER_CURRENT_BIT_IN_BULK)) {
                        boolean v = truthy(note);
                        if (overCurrent != null && overCurrent != v) {
                            c.warn("%s: overCurrentBitInBulk differs between runs; recorded false", run.name);
                            v = false;
                        }
                        overCurrent = v;
                    } else if (kind.equals(Tx.REV2M_NOTE)) {
                        rev2mNote = note;
                    } else {
                        c.warn("%s: unknown flag '%s' ignored", run.name, kind);
                    }
                } else {
                    c.warn("%s: unknown section '%s' ignored", run.name, section);
                }
            }
        }
        for (Map.Entry<String, Samples> e : failedCalls.map.entrySet()) {
            c.warn("%s: %d failed calls left out of the times", e.getKey(), e.getValue().n);
        }
        for (Map.Entry<String, Samples> e : context.map.entrySet()) {
            double[] v = e.getValue().toArray();
            Arrays.sort(v);
            c.say("context %s: n %d, p50 %s ms", e.getKey(), v.length,
                    fmt(org.firstinspires.ftc.shared.fieldmath.Stats.nearestRankSorted(v, v.length, 0.5)));
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        for (String kind : Tx.KINDS) {
            Samples s = cost.map.get(kind);
            if (s == null) {
                continue;
            }
            put(out, kind, dist(c, kind, s, FieldLabKeys.COST_BIN_MS, FieldLabKeys.COST_BINS));
            if (c.existing != null) {
                compareP50(c, kind, storedP50(c.existing.get(kind)), percentileOf(s), REPEAT_LIMIT_PCT,
                        "in fieldlab.json");
            }
        }
        // The two-day repeat: each later day against the first day that has the kind.
        if (costByDay.size() > 1) {
            for (String kind : Tx.KINDS) {
                String firstDay = null;
                double first = Double.NaN;
                for (Map.Entry<String, Groups> e : costByDay.entrySet()) {
                    Samples s = e.getValue().map.get(kind);
                    if (s == null) {
                        continue;
                    }
                    if (firstDay == null) {
                        firstDay = e.getKey();
                        first = percentileOf(s);
                    } else {
                        compareP50(c, kind + " on " + e.getKey(), first, percentileOf(s), REPEAT_LIMIT_PCT,
                                "on " + firstDay);
                    }
                }
            }
        }
        for (String kind : Tx.KINDS) {
            if (!cost.map.containsKey(kind)) {
                c.say("%s: not measured (the sim keeps its estimate)", kind);
            }
        }
        if (!gaps.map.isEmpty()) {
            Map<String, Object> g = obj();
            for (String k : Tx.REV2M_GAPS) {
                if (gaps.map.containsKey(k)) {
                    put(g, k, dist(c, Tx.REV2M_GET_DISTANCE + "." + k, gaps.get(k), FieldLabKeys.COST_BIN_MS,
                            FieldLabKeys.COST_BINS));
                }
            }
            out.put(Tx.REV2M_GET_DISTANCE, g);
        }
        if (rev2mNote != null) {
            if (cost.map.containsKey(Tx.I2C_REV2M_STATUS) || cost.map.containsKey(Tx.I2C_REV2M_RANGE)) {
                // The key says why the register path could not be timed; here it was timed.
                c.say("rev2m register path: %s (timed, so rev2mNote is left out)", rev2mNote);
            } else {
                out.put(Tx.REV2M_NOTE, rev2mNote);
                c.say("rev2mNote: %s (decision A14)", rev2mNote);
            }
        }
        if (!eh.map.isEmpty() || sideStall != null) {
            Map<String, Object> e = obj();
            for (String k : new String[]{Tx.EH_BULK, Tx.EH_SET_POWER, Tx.EH_RECONNECT}) {
                if (eh.map.containsKey(k)) {
                    put(e, k, dist(c, Tx.EH_TIMEOUT + "." + k, eh.get(k), FieldLabKeys.SLOW_BIN_MS,
                            FieldLabKeys.SLOW_BINS));
                }
            }
            if (sideStall != null) {
                e.put(Tx.EH_SIDE_THREAD_STALLS_CH, sideStall);
                c.say("ehTimeout.sideThreadStallsCH: %s", sideStall);
            }
            out.put(Tx.EH_TIMEOUT, e);
        }
        if (!fail.map.isEmpty()) {
            Map<String, Object> f = obj();
            for (String dev : Tx.FAIL_DEVICES) {
                if (!fail.map.containsKey(dev)) {
                    continue;
                }
                Map<String, Object> d = obj();
                put(d, Tx.FAIL_MS, dist(c, Tx.I2C_FAIL + "." + dev, fail.get(dev), FieldLabKeys.SLOW_BIN_MS,
                        FieldLabKeys.SLOW_BINS));
                Map<String, Integer> counts = reported.get(dev);
                String most = null;
                for (Map.Entry<String, Integer> e : counts.entrySet()) {
                    if (most == null || e.getValue() > counts.get(most)) {
                        most = e.getKey();
                    }
                }
                if (counts.size() > 1) {
                    c.warn("i2cFail.%s reported in more than one way %s; recorded '%s'", dev, counts, most);
                }
                d.put(Tx.FAIL_REPORTED, most);
                f.put(dev, d);
            }
            out.put(Tx.I2C_FAIL, f);
        }
        if (overCurrent != null) {
            out.put(Tx.OVER_CURRENT_BIT_IN_BULK, overCurrent);
            c.say("overCurrentBitInBulk: %s (decision J1)", overCurrent);
        }
        return out;
    }

    private static double percentileOf(Samples s) {
        double[] v = s.toArray();
        java.util.Arrays.sort(v);
        return org.firstinspires.ftc.shared.fieldmath.Stats.nearestRankSorted(v, v.length, 0.5);
    }
}
