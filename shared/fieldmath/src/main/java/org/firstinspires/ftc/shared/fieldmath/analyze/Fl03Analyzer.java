package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.Arrays;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Cpu;
import org.firstinspires.ftc.shared.fieldmath.Stats;

/**
 * FL-03 CPU Factor to {@code cpuFactor} (M2-PLAN.md 3.3, 3.4, 5.1, G2). Card rows {@code kernel,run,calls,ns,bytes}:
 * one row per timed run of a kernel ({@code ns} for all {@code calls}, {@code bytes} allocated in the run). K7's grid
 * build is the row kernel {@link #K7_GRID} ({@code ns} for {@code calls} builds). {@code bytes} below 0 means the hub
 * had no allocation meter. The header {@code checksums} ({@link CardFormat#H_CHECKSUMS}) is {@code ok} when every
 * kernel's checksum equalled the laptop's pin; anything else is warned (the hub did not run the same work).
 * <ul>
 *   <li>{@code hubNsPerCall}: per kernel, the median over runs of ns per call (3 significant digits).</li>
 *   <li>{@code spreadPct}: (max - min) / median of the runs' ns per call, percent; warns over
 *   {@link #SPREAD_LIMIT_PCT} [est].</li>
 *   <li>{@code k7}: the grid build (median, ms), the call time (ms), and bytes per call (median).</li>
 * </ul>
 * {@code surfaceRebuildEstimateS} needs the laptop's rebuild time and is left to the test that has it.
 */
public final class Fl03Analyzer extends CardAnalyzer {
    public static final double SPREAD_LIMIT_PCT = 10.0;
    public static final String K7_GRID = CardFormat.FL03_K7_GRID;

    @Override
    public String card() {
        return "FL-03";
    }

    @Override
    public String section() {
        return FieldLabKeys.CPU_FACTOR;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        Groups perCall = new Groups();
        Groups bytesPerCall = new Groups();
        Samples grid = new Samples();
        long samples = 0;
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            String sums = t.header(CardFormat.H_CHECKSUMS);
            if (sums != null && !sums.isEmpty() && !sums.equals(CardFormat.CHECKSUMS_OK)) {
                c.warn("%s: kernel checksums differ from the laptop's (%s): the hub did not run the same work",
                        run.name, sums);
            }
            for (int r = 0; r < t.rowCount(); r++) {
                String k = t.cell(r, "kernel");
                long calls = t.longAt(r, "calls");
                long ns = t.longAt(r, "ns");
                if (k.equals(K7_GRID)) {
                    grid.add(ns / 1e6 / Math.max(calls, 1L));
                    continue;
                }
                if (!Arrays.asList(Cpu.KERNELS).contains(k)) {
                    c.warn("%s: unknown kernel '%s' ignored", run.name, k);
                    continue;
                }
                if (calls <= 0) {
                    c.warn("%s: kernel %s run with %d calls ignored", run.name, k, calls);
                    continue;
                }
                perCall.add(k, (double) ns / calls);
                String b = t.cell(r, "bytes");
                if (!b.isEmpty() && Double.parseDouble(b) >= 0) {
                    bytesPerCall.add(k, Double.parseDouble(b) / calls);
                }
                samples += calls;
            }
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        Map<String, Object> hub = obj();
        Map<String, Object> spread = obj();
        for (String k : Cpu.KERNELS) {
            Samples s = perCall.map.get(k);
            if (s == null) {
                c.say("%s: not run (F = 8 [est] stays for it)", k);
                continue;
            }
            double[] v = s.toArray();
            Arrays.sort(v);
            double med = median(v);
            double pct = (v[v.length - 1] - v[0]) / med * 100;
            hub.put(k, FieldLabJson.ratio(med));
            spread.put(k, FieldLabJson.ratio(pct));
            c.say("%s: %s ns per call (median of %d runs), spread %s%%", k, fmt(med), v.length, fmt(pct));
            if (pct > SPREAD_LIMIT_PCT) {
                c.warn("%s: run spread %s%% is over %s%%: re-run FL-03", k, fmt(pct), fmt(SPREAD_LIMIT_PCT));
            }
        }
        if (!hub.isEmpty()) {
            out.put(Cpu.HUB_NS_PER_CALL, hub);
            out.put(Cpu.SPREAD_PCT, spread);
        }
        Map<String, Object> k7 = obj();
        if (grid.n > 0) {
            double[] g = grid.toArray();
            Arrays.sort(g);
            k7.put(Cpu.K7_GRID_BUILD_MS, FieldLabJson.ms(median(g)));
            c.say("K7 grid build: %s ms", fmt(median(g)));
        }
        Samples k7calls = perCall.map.get("K7");
        if (k7calls != null) {
            double[] v = k7calls.toArray();
            Arrays.sort(v);
            k7.put(Cpu.K7_CALL_MS, FieldLabJson.ms(median(v) / 1e6));
        }
        Samples k7bytes = bytesPerCall.map.get("K7");
        if (k7bytes != null) {
            double[] v = k7bytes.toArray();
            Arrays.sort(v);
            k7.put(Cpu.K7_BYTES_PER_CALL, FieldLabJson.ratio(median(v)));
            c.say("K7: %s bytes per call", fmt(median(v)));
        }
        if (!k7.isEmpty()) {
            out.put(Cpu.K7, k7);
        }
        return out;
    }

    /** The nearest-rank median of sorted values (always one of the runs). */
    static double median(double[] sorted) {
        return Stats.nearestRankSorted(sorted, sorted.length, 0.5);
    }
}
