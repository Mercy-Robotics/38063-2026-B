package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.shared.bench.MixOp;
import org.firstinspires.ftc.shared.bench.TxMix;
import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;
import org.junit.Test;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * {@link LoopPeriodSampler} (M2-PLAN.md 1.1, G5; TEST-PLAN.md 6.2): FL-02's QUIET mix charged through {@link SimTiming}
 * against the histogram. A self-consistent fixture passes; a fixture whose costs are doubled is flagged "stale cost
 * table"; the real empty file reports "no histogram [est]" and passes; with a real histogram the check is hard.
 */
public class LoopPeriodSamplerTest {

    @Test
    public void aSelfConsistentFixturePasses() {
        IoCostTable t = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        LoopPeriodSampler.Result r = LoopPeriodSampler.check(t);
        System.out.println(r.report);
        assertTrue(r.report, r.histogram);
        assertFalse(r.report, r.stale);
        assertTrue(r.report, r.passed());
        assertTrue(r.report, Math.abs(r.p50Off) <= LoopPeriodSampler.STALE_FRACTION);
        assertTrue(r.report, r.report.contains("within 20%"));
    }

    @Test
    public void doubledCostsAreFlaggedStale() {
        IoCostTable t = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.DOUBLED));
        LoopPeriodSampler.Result r = LoopPeriodSampler.check(t);
        System.out.println(r.report);
        assertTrue(r.report, r.histogram);
        assertTrue(r.report, r.stale);
        assertFalse(r.report, r.passed());
        assertTrue(r.report, r.report.contains("stale cost table"));
        assertTrue("doubled costs run long: " + r.report, r.p50Off > LoopPeriodSampler.STALE_FRACTION);
    }

    @Test
    public void theRealFileReportsOrChecks() {
        IoCostTable t = IoCostTable.load();
        LoopPeriodSampler.Result r = LoopPeriodSampler.check(t);
        System.out.println(r.report);
        if (t.quietPeriods() == null) {
            assertFalse(r.histogram);
            assertTrue(r.report, r.report.contains("no histogram [est]"));
            assertTrue(r.report, r.passed());
        } else {
            assertTrue("hard with a real histogram: " + r.report, r.passed());
        }
    }

    @Test
    public void theMixIsChargedOpByOpWithNoCompute() {
        // Middle case, compute 0, floor 0: a QUIET loop is 2 bulk (5 ms) + the Pinpoint (3 ms) + 6 writes (6 ms) =
        // 14 ms, plus a paced I2C read on some loops (3 or 6 ms); log-normal jitter around each median.
        Distribution d = LoopPeriodSampler.simulate(IoCostTable.middleCase(), TxMix.QUIET, 1, 3000);
        assertTrue(d.toString(), d.p50 > 13.0 && d.p50 < 17.0);
        Distribution e = LoopPeriodSampler.simulate(IoCostTable.middleCase(), TxMix.EMPTY, 1, 3000);
        assertTrue("EMPTY makes no hardware call: " + e, e.p95 < 1.0);
        for (MixOp op : MixOp.values()) {
            assertEquals(op.costKey, IoCostTable.FINE_KEYS[LoopPeriodSampler.fineKind(op)]);
        }
    }

    @Test
    public void theCheckRepeatsPerSeed() {
        IoCostTable t = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        assertEquals(LoopPeriodSampler.check(t, 7, 5000).report, LoopPeriodSampler.check(t, 7, 5000).report);
    }

    // ------------------------------------------------------------------- an independent expectation (M2 review M1, m6)

    /** Each fine cost of the hand table, ms, at a 0.1 ms bin center (synthetic, not a measurement). */
    private static double handCostMs(int fine) {
        return 0.25 + 0.1 * fine;
    }

    /** FL-02's loop body on the hub in the hand table (the EMPTY p50), ms: synthetic. */
    static final double HAND_OVERHEAD_MS = 5.0;

    /**
     * A fieldlab.json built by hand: every fine cost a narrow distribution at {@link #handCostMs}, the EMPTY and QUIET
     * histograms of the competition variant written from the mix's own ops (not from the sampler): a QUIET loop is the
     * sum of its ops' costs plus the loop body {@code overheadMs}; no spikes (rate 0). {@code withEmpty} false leaves
     * out the EMPTY run and the floor (the loop body is then unknown to the sim).
     */
    @SuppressWarnings("unchecked")
    static IoCostTable handTable(double overheadMs, boolean withEmpty) {
        Map<String, Object> full = (Map<String, Object>) FieldLabJson.parse(
                SimFiles.read(IoCostTableTest.Fixtures.file(IoCostTableTest.Fixtures.CONSISTENT)));
        Map<String, Object> values = (Map<String, Object>) full.get(FieldLabKeys.VALUES);
        Map<String, Object> tx = (Map<String, Object>) values.get(FieldLabKeys.TX_COSTS);
        for (int f = 0; f < IoCostTable.FINE_COUNT; f++) {
            double[] one = new double[100];
            java.util.Arrays.fill(one, handCostMs(f));
            tx.put(IoCostTable.FINE_KEYS[f], Distribution.fromSamples(one, FieldLabKeys.COST_BIN_MS,
                    FieldLabKeys.COST_BINS).toJson());
        }
        Map<String, Object> loop = (Map<String, Object>) values.get(FieldLabKeys.LOOP_PERIOD);
        Map<String, Object> keepMeta = new LinkedHashMap<>();
        keepMeta.put(FieldLabKeys.Meta.KEY, loop.get(FieldLabKeys.Meta.KEY));
        loop.clear();
        loop.putAll(keepMeta);
        int n = LoopPeriodSampler.LOOPS;
        double[] quiet = new double[n];
        MixOp[] ops = new MixOp[TxMix.MAX_OPS];
        for (int i = 0; i < n; i++) {
            int k = TxMix.QUIET.ops(i, ops);
            double sum = overheadMs;
            for (int j = 0; j < k; j++) {
                sum += handCostMs(IoCostTable.fineIndex(ops[j].costKey));
            }
            quiet[i] = sum;
        }
        Map<String, Object> q = new LinkedHashMap<>();
        q.put(Loop.COMPETITION, Distribution.fromSamples(quiet, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS)
                .toJson());
        loop.put(Loop.QUIET, q);
        if (withEmpty) {
            double[] empty = new double[1000];
            java.util.Arrays.fill(empty, overheadMs);
            Map<String, Object> e = new LinkedHashMap<>();
            e.put(Loop.COMPETITION, Distribution.fromSamples(empty, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS)
                    .toJson());
            loop.put(Loop.EMPTY, e);
            loop.put(Loop.FLOOR_MS, FieldLabJson.ms(overheadMs));
        }
        Map<String, Object> spikes = new LinkedHashMap<>();
        spikes.put(Loop.SPIKE_THRESHOLD_MS, FieldLabJson.ms(8));
        spikes.put(Loop.SPIKE_RATE_PER_LOOP, FieldLabJson.ratio(0));
        loop.put(Loop.SPIKES, spikes);
        return IoCostTable.of(FieldLabData.parse(FieldLabJson.write(full) + "\n"));
    }

    @Test
    public void aHandBuiltHubLoopWithItsOwnOverheadPasses() {
        IoCostTable t = handTable(HAND_OVERHEAD_MS, true);
        assertEquals(Loop.COMPETITION, t.loopVariant());
        assertEquals("the loop body is the EMPTY p50 of the same variant", HAND_OVERHEAD_MS, t.loopOverheadMs(), 0.0);
        assertTrue("a clean run with no spikes is measured (rate 0)", t.spikesMeasured());
        assertEquals(0.0, t.spikeRate(), 0.0);
        LoopPeriodSampler.Result r = LoopPeriodSampler.check(t);
        System.out.println(r.report);
        assertTrue(r.report, r.histogram);
        assertTrue(r.report, r.passed());
        assertTrue("the additive overhead matches the hand p50 closely: " + r.report, Math.abs(r.p50Off) < 0.05);
        assertTrue(r.report, Math.abs(r.p95Off) < 0.05);
        assertTrue(r.report, r.report.contains("loop overhead 5.0 ms (EMPTY competition p50)"));
    }

    @Test
    public void withoutTheLoopBodyTheSameTableLooksStale() {
        // The hub's QUIET loops hold a 5 ms loop body; a sim without it runs about 5 ms short (over 20% here).
        IoCostTable t = handTable(HAND_OVERHEAD_MS, false);
        assertEquals(0.0, t.loopOverheadMs(), 0.0);
        LoopPeriodSampler.Result r = LoopPeriodSampler.check(t);
        System.out.println(r.report);
        assertTrue(r.report, r.stale);
        assertTrue(r.report, r.p50Off < -LoopPeriodSampler.STALE_FRACTION);
    }
}
