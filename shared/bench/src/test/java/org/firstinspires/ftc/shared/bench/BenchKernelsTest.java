package org.firstinspires.ftc.shared.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.math.BigDecimal;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.junit.Test;

/**
 * The laptop side of FL-03 (TEST-PLAN.md 4.20, M2-PLAN.md 3.2, G3, G21). Report only for the times: every kernel runs
 * through {@link BenchRunner} (3 runs, or 20 with {@code -Pqb.bench=full}) and the result goes to
 * {@code build/reports/bench-laptop.json}. Hard checks: each kernel's checksum is the pinned one (so the hub and the
 * laptop run the same work), each call is a pure function of its index, K1 to K6 allocate 0 bytes per call after setup
 * (K7 reports its bytes), and K5 visits 600 nodes and scores 432 sequences.
 */
public class BenchKernelsTest {
    static final String REPORT = "build/reports/bench-laptop.json";

    static int runs() {
        return "full".equalsIgnoreCase(System.getProperty("qb.bench", "short")) ? 20 : 3;
    }

    @Test
    public void everyKernelHasItsPinnedChecksum() {
        List<String> bad = new ArrayList<String>();
        for (Kernel k : Kernels.all()) {
            k.setup();
            long got = BenchRunner.checksum(k);
            if (got != k.expectedChecksum()) {
                bad.add(k.id() + " = " + got + "L (pinned " + k.expectedChecksum() + "L)");
            }
        }
        if (!bad.isEmpty()) {
            fail("kernel checksums changed (update Checksums only for a deliberate kernel change; stored hub ns go"
                    + " stale):\n  " + join(bad));
        }
    }

    /** A tiny synthetic kernel: 10 calls per run, 100 warm-up calls, checksum 45 (0 + 1 + ... + 9). */
    private static Kernel tiny() {
        return new Kernel() {
            public String id() {
                return "tiny";
            }

            public void setup() {
            }

            public long call(int i) {
                return i;
            }

            public int callsPerRun() {
                return 10;
            }

            public int warmupCalls() {
                return 100;
            }

            public long expectedChecksum() {
                return 45;
            }
        };
    }

    @Test
    public void aCancelledRunEndsBetweenRunsWithTheRunsSoFar() {
        final int warmChecks = (100 + BenchRunner.CANCEL_CHECK_CALLS - 1) / BenchRunner.CANCEL_CHECK_CALLS;
        final int[] asked = {0};
        BenchRunner.Result r = BenchRunner.run(tiny(), 20, null, () -> ++asked[0] > warmChecks + 3);
        assertEquals("FL-03's stop ends within one run, keeping the runs done", 3, r.runs());
        assertTrue(r.checksumsOk());
        assertEquals(0, BenchRunner.run(tiny(), 20, null, () -> true).runs());
        assertEquals(20, BenchRunner.run(tiny(), 20, null, () -> false).runs());
        assertEquals(20, BenchRunner.run(tiny(), 20, null).runs());
    }

    @Test
    public void callsArePureFunctionsOfTheirIndex() {
        for (Kernel k : Kernels.all()) {
            k.setup();
            int last = k.callsPerRun() - 1;
            long a = k.call(last);
            k.call(0);
            k.call(1);
            assertEquals(k.id() + " call(i) depends on earlier calls", a, k.call(last));
        }
    }

    @Test
    public void kernelIdsAndCountsAreTheFl03List() {
        Kernel[] all = Kernels.all();
        assertEquals(Kernels.IDS.length, all.length);
        for (int i = 0; i < all.length; i++) {
            assertEquals(Kernels.IDS[i], all[i].id());
            assertTrue(all[i].id() + " callsPerRun", all[i].callsPerRun() > 0);
            assertTrue(all[i].id() + " warmupCalls", all[i].warmupCalls() > 0);
        }
        for (int i = 0; i < FieldLabKeys.Cpu.KERNELS.length; i++) {
            assertEquals(FieldLabKeys.Cpu.KERNELS[i], all[i].id());
        }
    }

    @Test
    public void plannerSearchIs600NodesAnd432Sequences() {
        K5PlannerSearch k = new K5PlannerSearch();
        k.setup();
        for (int i = 0; i < 20; i++) {
            k.call(i);
            assertEquals(K5PlannerSearch.NODES, k.lastNodes());
            assertEquals(K5PlannerSearch.SEQUENCES, k.lastSequences());
        }
    }

    @Test
    public void surfaceLookupIs69By3By131With20Lookups() {
        assertEquals(69 * 3 * 131, K3SurfaceLookup.NA * K3SurfaceLookup.NB * K3SurfaceLookup.NC);
        assertEquals(20, K3SurfaceLookup.LOOKUPS);
        assertEquals(1000, K6SurfaceBuild.CELLS);
        assertEquals(500, K1Rk4Flight.STEPS);
    }

    @Test
    public void pathfinderFindsARouteOnTheSyntheticGrid() {
        PathfinderKernel k = PathfinderKernel.find();
        k.setup();
        for (int i = 0; i < 6; i++) {
            assertTrue("K7 call " + i + " found no route", k.call(i) != -1);
        }
    }

    @Test
    public void benchReport() throws IOException {
        ThreadAlloc meter = ThreadAlloc.create();
        int runs = runs();
        Map<String, Object> ns = new LinkedHashMap<String, Object>();
        Map<String, Object> spread = new LinkedHashMap<String, Object>();
        Map<String, Object> calls = new LinkedHashMap<String, Object>();
        Map<String, Object> bytes = new LinkedHashMap<String, Object>();
        Map<String, Object> k7 = new LinkedHashMap<String, Object>();
        StringBuilder console = new StringBuilder("bench (laptop, " + runs + " runs):\n");
        List<String> allocating = new ArrayList<String>();
        for (Kernel k : Kernels.all()) {
            BenchRunner.Result r = BenchRunner.run(k, runs, meter);
            assertTrue(k.id() + " checksum changed between runs", r.checksumsOk());
            double perCall = r.medianNsPerCall();
            double bytesPerCall = -1;
            if (meter != null) {
                long best = Long.MAX_VALUE;
                int window = Math.max(1, Math.min(k.callsPerRun(), 2000));
                for (int w = 0; w < 6 && best > 0; w++) {
                    best = Math.min(best, meter.window(k, w * window, window));
                }
                bytesPerCall = (double) best / window;
                if (Kernels.allocationFree(k.id()) && best > 0) {
                    allocating.add(k.id() + " allocates " + best + " bytes in " + window + " calls");
                }
            }
            ns.put(k.id(), FieldLabJson.ratio(perCall));
            spread.put(k.id(), FieldLabJson.ratio(r.spreadPct()));
            calls.put(k.id(), FieldLabJson.count(k.callsPerRun()));
            bytes.put(k.id(), bytesPerCall < 0 ? null : FieldLabJson.ratio(bytesPerCall));
            if (k.id().equals("K7")) {
                k7.put(FieldLabKeys.Cpu.K7_CALL_MS, FieldLabJson.ms(perCall / 1e6));
                k7.put(FieldLabKeys.Cpu.K7_BYTES_PER_CALL, bytesPerCall < 0 ? null : FieldLabJson.ratio(bytesPerCall));
            } else if (k.id().equals("K7grid")) {
                k7.put(FieldLabKeys.Cpu.K7_GRID_BUILD_MS, FieldLabJson.ms(perCall / 1e6));
            }
            console.append(String.format("  %-6s %12.1f ns/call  spread %5.1f%%  %8.1f bytes/call  %d calls x %d runs%n",
                    k.id(), perCall, r.spreadPct(), bytesPerCall, k.callsPerRun(), runs));
        }
        Map<String, Object> root = new LinkedHashMap<String, Object>();
        root.put("schema", BigDecimal.ONE);
        root.put("note", "Laptop side of FL-03 (BenchKernelsTest, report only): ns per call (median over runs), run"
                + " spread (max - min) / median in percent, and bytes per call.");
        root.put("runs", FieldLabJson.count(runs));
        root.put("java", System.getProperty("java.version", "?"));
        root.put("laptopNsPerCall", ns);
        root.put(FieldLabKeys.Cpu.SPREAD_PCT, spread);
        root.put("callsPerRun", calls);
        root.put("bytesPerCall", bytes);
        root.put(FieldLabKeys.Cpu.K7, k7);
        File out = new File(REPORT);
        out.getParentFile().mkdirs();
        try (Writer w = new OutputStreamWriter(new FileOutputStream(out), StandardCharsets.UTF_8)) {
            w.write(FieldLabJson.write(root));
            w.write("\n");
        }
        System.out.print(console);
        System.out.println("  wrote " + out.getPath());
        if (meter == null) {
            System.out.println("  (no ThreadMXBean allocation counter: the 0-byte check is skipped)");
        }
        if (!allocating.isEmpty()) {
            fail("kernels must not allocate after setup:\n  " + join(allocating));
        }
    }

    private static String join(List<String> l) {
        StringBuilder b = new StringBuilder();
        for (String s : l) {
            if (b.length() > 0) {
                b.append("\n  ");
            }
            b.append(s);
        }
        return b.toString();
    }
}
