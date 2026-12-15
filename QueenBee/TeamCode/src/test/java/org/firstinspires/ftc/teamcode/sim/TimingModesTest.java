package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.junit.Test;

import java.util.Arrays;
import java.util.Locale;

/**
 * The timing modes (ARCHITECTURE.md 19.1, M1 G16, M2-PLAN.md 6): IDEAL is a fixed 20 ms loop; CHARGED charges each
 * transaction by the cost table with jitter and spikes. Each repeats bit for bit per seed.
 *
 * <p>Tests that assert estimate numbers pin {@link IoCostTable#middleCase()} (G12), so they hold when
 * {@code data/fieldlab.json} fills. M2 adds: the estimate path repeats M1's loop starts bit for bit (a stored hash of
 * the M1 CHARGED idle run); the measured path repeats per seed; measured draws follow the fixture histogram within 2%
 * at p50 and p95 over 20,000 draws.
 */
public class TimingModesTest {
    static final int LOOPS = 300;
    /**
     * The hash of M1's CHARGED idle loop starts (seed 5, {@value #LOOPS} loops), recorded on the M1 code at
     * {@code 343be98} before any M2 change: the estimate path must make exactly these. Re-taken in the M3 integration
     * (was {@code 0x27970149426874bf}): the robot's INIT loops now carry M3's own I2C traffic (PinpointSetup's settings
     * write and read-back, the IMU fast-heading slot), so the same estimate path sees different transactions; the
     * timing model itself did not change.
     */
    static final long M1_CHARGED_IDLE_HASH = 0x9459f25b3f49468eL;
    static final int DRAWS = 20_000;

    @Test
    public void idleRepeatsBitForBitPerSeedInBothModes() {
        for (SimTiming.Mode mode : SimTiming.Mode.values()) {
            long[] a = loopStarts(mode, 5, IoCostTable.middleCase());
            long[] b = loopStarts(mode, 5, IoCostTable.middleCase());
            assertArrayEquals(mode + " repeats", a, b);
        }
    }

    @Test
    public void drivenRunRepeatsBitForBitInCharged() {
        assertEquals(drivenHash(8), drivenHash(8));
    }

    @Test
    public void idealIsAFixed20MsLoop() {
        long[] t = loopStarts(SimTiming.Mode.IDEAL, 6, IoCostTable.load());
        for (int i = 1; i < t.length; i++) {
            assertEquals(SimTiming.IDEAL_PERIOD_NS, t[i] - t[i - 1]);
        }
    }

    @Test
    public void chargedCostsTheMiddleCaseWithJitter() {
        long[] t = loopStarts(SimTiming.Mode.CHARGED, 7, IoCostTable.middleCase());
        long min = Long.MAX_VALUE;
        long max = 0;
        double sum = 0;
        for (int i = 1; i < t.length; i++) {
            long d = t[i] - t[i - 1];
            min = Math.min(min, d);
            max = Math.max(max, d);
            sum += d;
        }
        double meanMs = sum / (t.length - 1) / 1e6;
        assertTrue("a still TeleOp loop costs a few ms to about 15 ms: " + meanMs, meanMs > 5.0 && meanMs < 16.0);
        assertTrue("jitter: periods differ", max > min);
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(7).costTable(IoCostTable.middleCase()),
                SimTiming.Mode.CHARGED, new SimKineticPort());
        assertTrue(r.summary("none"), r.summary("none").contains("estimated costs"));
    }

    @Test
    public void spikesComeOnAboutPointThreePercentOfLoops() {
        SimTiming t = new SimTiming(SimTiming.Mode.CHARGED, IoCostTable.middleCase(), 99);
        long start = 0;
        int n = 20_000;
        for (int i = 0; i < n; i++) {
            t.beginLoop(start);
            long next = t.nextLoopStartNs();
            start = next;
        }
        assertTrue("spikes " + t.spikes() + " of " + n + " (0.3% is 60)", t.spikes() >= 30 && t.spikes() <= 100);
    }

    @Test
    public void theEstimatePathRepeatsM1BitForBit() {
        long[] t = loopStarts(SimTiming.Mode.CHARGED, 5, IoCostTable.middleCase());
        assertEquals("CHARGED idle loop starts on the middle case equal M1's (G12)",
                Long.toHexString(M1_CHARGED_IDLE_HASH), Long.toHexString(hash(t)));
        // The real file, while it holds no costs and no loop data, is the same estimate path.
        IoCostTable real = IoCostTable.load();
        if (!real.measured && !real.partly && !real.floorMeasured() && !real.spikesMeasured()) {
            assertEquals(Long.toHexString(M1_CHARGED_IDLE_HASH),
                    Long.toHexString(hash(loopStarts(SimTiming.Mode.CHARGED, 5, real))));
        }
    }

    @Test
    public void theMeasuredPathRepeatsPerSeed() {
        IoCostTable fx = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        assertTrue(fx.source, fx.measured);
        long[] a = loopStarts(SimTiming.Mode.CHARGED, 5, fx);
        long[] b = loopStarts(SimTiming.Mode.CHARGED, 5, fx);
        long[] c = loopStarts(SimTiming.Mode.CHARGED, 6, fx);
        assertArrayEquals("same seed, same loop starts", a, b);
        assertFalse("another seed differs", Arrays.equals(a, c));
        assertFalse("the measured table charges other costs than the middle case",
                Arrays.equals(a, loopStarts(SimTiming.Mode.CHARGED, 5, IoCostTable.middleCase())));
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(5).costTable(fx), SimTiming.Mode.CHARGED,
                new SimKineticPort());
        assertTrue(r.summary("none"), r.summary("none").contains("measured costs (FieldLab FL-01"));
        assertEquals("the loop floor T is FL-02's", (long) (fx.floorMs() * 1e6), r.timing.floorNs());
    }

    @Test
    public void measuredDrawsFollowTheFixtureHistogram() {
        IoCostTable fx = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        StringBuilder report = new StringBuilder();
        for (int f = 0; f < IoCostTable.FINE_COUNT; f++) {
            Distribution d = fx.fineDistribution(f);
            SimTiming t = new SimTiming(SimTiming.Mode.CHARGED, fx, 1000 + f);
            t.beginLoop(0);
            double[] ms = new double[DRAWS];
            for (int i = 0; i < DRAWS; i++) {
                long at = t.cursorNs();
                t.chargeCost(f);
                ms[i] = (t.cursorNs() - at) * 1e-6;
            }
            Arrays.sort(ms);
            double p50 = ms[(int) Math.ceil(0.50 * DRAWS) - 1];
            double p95 = ms[(int) Math.ceil(0.95 * DRAWS) - 1];
            double h50 = d.sample(0.50);
            double h95 = d.sample(0.95);
            report.append(String.format(Locale.ROOT, "%s draws p50 %.4f p95 %.4f; histogram %.4f %.4f; stored %s %s%n",
                    IoCostTable.FINE_KEYS[f], p50, p95, h50, h95, d.p50, d.p95));
            assertEquals(IoCostTable.FINE_KEYS[f] + " p50\n" + report, h50, p50, 0.02 * h50);
            assertEquals(IoCostTable.FINE_KEYS[f] + " p95\n" + report, h95, p95, 0.02 * h95);
            // The histogram's own quantiles sit within one bin of the stored exact percentiles.
            assertEquals(d.p50, h50, d.binWidth + 0.02 * d.p50);
            assertEquals(d.p95, h95, d.binWidth + 0.02 * d.p95);
        }
        System.out.print("TIMING-MODES histogram draws\n" + report);
    }

    @Test
    public void measuredKindsDrawFromTheirMixture() {
        IoCostTable fx = IoCostTable.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        SimTiming t = new SimTiming(SimTiming.Mode.CHARGED, fx, 3);
        t.beginLoop(0);
        double sum = 0;
        int n = DRAWS;
        for (int i = 0; i < n; i++) {
            long at = t.charge(org.firstinspires.ftc.teamcode.core.TxKind.WRITE);
            sum += (t.cursorNs() - at) * 1e-6;
        }
        double expect = 0;
        for (int f : new int[]{IoCostTable.WRITE_MOTOR_CH, IoCostTable.WRITE_MOTOR_EH, IoCostTable.WRITE_SERVO,
                IoCostTable.WRITE_CR_SERVO}) {
            expect += fx.fineDistribution(f).mean / 4.0;
        }
        assertEquals("a WRITE draw is an equal mix of the four write kinds (G4)", expect, sum / n,
                0.03 * expect + 0.05);
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static long[] loopStarts(SimTiming.Mode mode, long seed, IoCostTable costs) {
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(seed).costTable(costs), mode, new SimKineticPort());
        long[] t = new long[LOOPS];
        for (int i = 0; i < LOOPS; i++) {
            t[i] = r.nextLoopStartNs();
            r.loop();
        }
        return t;
    }

    /** The FNV-style mix of {@code SimWorld.stateHash} over the loop starts. */
    static long hash(long[] t) {
        long h = 1125899906842597L;
        for (long v : t) {
            h ^= v;
            h *= 0x100000001b3L;
            h ^= h >>> 29;
        }
        return h;
    }

    private static long drivenHash(long seed) {
        Scenarios.PedroRun run = Scenarios.driveQuiet(new SimWorld.Options().seed(seed)
                        .costTable(IoCostTable.middleCase()), SimTiming.Mode.CHARGED, new SimKineticPort());
        run.runner.loops(200);
        return run.runner.world.stateHash() ^ run.runner.nextLoopStartNs();
    }
}
