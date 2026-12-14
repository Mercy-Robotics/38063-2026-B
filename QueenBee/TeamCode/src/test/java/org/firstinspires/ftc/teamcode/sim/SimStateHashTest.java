package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.junit.Test;

/**
 * Determinism (ARCHITECTURE.md 19, TEST-PLAN.md 6.2): the same seed gives the same world state hash at 1x (each loop
 * paced to real time with a sleep) and at maximum speed, in CHARGED timing, through a driven run; another seed gives
 * another hash. The sim reads no wall clock, so pacing cannot reach it.
 */
public class SimStateHashTest {
    static final int LOOPS = 120;

    @Test
    public void sameSeedSameHashAtOneXAndAtMaximumSpeed() {
        long fast = run(31, false);
        long paced = run(31, true);
        assertEquals("1x and maximum speed", fast, paced);
        assertNotEquals("another seed", fast, run(32, false));
    }

    private static long run(long seed, boolean realTime) {
        Scenarios.PedroRun run = Scenarios.driveQuiet(new SimWorld.Options().seed(seed), SimTiming.Mode.CHARGED,
                new SimKineticPort());
        MatchRunner r = run.runner;
        for (int i = 0; i < LOOPS; i++) {
            long before = r.world.nowNs();
            r.loop();
            if (realTime) {
                long ms = (r.world.nowNs() - before) / 1_000_000L;
                try {
                    Thread.sleep(Math.max(1L, Math.min(30L, ms)));
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            }
        }
        return r.world.stateHash();
    }
}
