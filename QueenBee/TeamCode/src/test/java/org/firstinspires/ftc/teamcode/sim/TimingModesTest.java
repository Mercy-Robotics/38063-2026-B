package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The two M1 timing modes (ARCHITECTURE.md 19.1, G16): IDEAL is a fixed 20 ms loop; CHARGED charges each transaction
 * by the estimated cost table (the ARCHITECTURE.md 5.7 middle case while {@code data/fieldlab.json} is empty) with
 * log-normal jitter and rare 10 to 30 ms spikes. Each repeats bit for bit per seed, and the run summary says
 * "estimated costs".
 */
public class TimingModesTest {
    static final int LOOPS = 300;

    @Test
    public void idleRepeatsBitForBitPerSeedInBothModes() {
        for (SimTiming.Mode mode : SimTiming.Mode.values()) {
            long[] a = loopStarts(mode, 5);
            long[] b = loopStarts(mode, 5);
            assertArrayEquals(mode + " repeats", a, b);
        }
    }

    @Test
    public void drivenRunRepeatsBitForBitInCharged() {
        assertEquals(drivenHash(8), drivenHash(8));
    }

    @Test
    public void idealIsAFixed20MsLoop() {
        long[] t = loopStarts(SimTiming.Mode.IDEAL, 6);
        for (int i = 1; i < t.length; i++) {
            assertEquals(SimTiming.IDEAL_PERIOD_NS, t[i] - t[i - 1]);
        }
    }

    @Test
    public void chargedCostsTheMiddleCaseWithJitter() {
        long[] t = loopStarts(SimTiming.Mode.CHARGED, 7);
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
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(7), SimTiming.Mode.CHARGED,
                new SimKineticPort());
        assertTrue(r.summary("none"), r.summary("none").contains("estimated costs"));
    }

    @Test
    public void spikesComeOnAboutPointThreePercentOfLoops() {
        SimTiming t = new SimTiming(SimTiming.Mode.CHARGED, IoCostTable.load(), 99);
        long start = 0;
        int n = 20_000;
        for (int i = 0; i < n; i++) {
            t.beginLoop(start);
            long next = t.nextLoopStartNs();
            start = next;
        }
        assertTrue("spikes " + t.spikes() + " of " + n + " (0.3% is 60)", t.spikes() >= 30 && t.spikes() <= 100);
    }

    private static long[] loopStarts(SimTiming.Mode mode, long seed) {
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(seed), mode, new SimKineticPort());
        long[] t = new long[LOOPS];
        for (int i = 0; i < LOOPS; i++) {
            t[i] = r.nextLoopStartNs();
            r.loop();
        }
        return t;
    }

    private static long drivenHash(long seed) {
        Scenarios.PedroRun run = Scenarios.driveQuiet(new SimWorld.Options().seed(seed), SimTiming.Mode.CHARGED,
                new SimKineticPort());
        run.runner.loops(200);
        return run.runner.world.stateHash() ^ run.runner.nextLoopStartNs();
    }
}
