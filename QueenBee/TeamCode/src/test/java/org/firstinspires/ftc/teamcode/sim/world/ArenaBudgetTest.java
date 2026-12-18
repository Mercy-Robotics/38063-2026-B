package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Assume;
import org.junit.Test;

/**
 * {@code ArenaBudgetTest} (AUTONOMY.md 10 and 11.1): the arena keeps the sim fast and allocation-free. A 150 s match
 * slice with 3 agents and 40 balls (75,000 physics steps) runs the arena within {@link #ARENA_STEP_BUDGET_US} per step
 * on average and the whole world (plants, balls, arena) within {@link #MATCH_BUDGET_S} of wall time, so a TeleOp
 * benchmark of 200 seeds stays a desktop job; and a steady-state second of arena steps allocates nothing. Wall-clock
 * time is read here only to check the budget; the sim itself never reads it.
 */
public class ArenaBudgetTest {
    /**
     * Mean arena cost per physics step on the desktop (us) [budget]: a twentieth of the 2 ms step, so the arena alone
     * runs 20 times faster than the match clock even on a loaded laptop (measured 12 to 32 us with other builds).
     */
    static final double ARENA_STEP_BUDGET_US = 100.0;
    /** Wall time for a 150 s physics-only match with the arena (s) [budget]. */
    static final double MATCH_BUDGET_S = 20.0;

    @Test
    public void aFullMatchWithThreeAgentsAndFortyBallsStaysInTheBudget() {
        double base = matchWallS(false);
        double with = matchWallS(true);
        long steps = 150_000_000_000L / SimWorld.STEP_NS;
        double perStepUs = Math.max(0.0, with - base) * 1e6 / steps;
        System.out.printf(java.util.Locale.ROOT, "ARENA-BUDGET: %d steps, world %.2f s, with the arena %.2f s, "
                + "arena %.2f us/step%n", steps, base, with, perStepUs);
        assertTrue("arena per step " + perStepUs + " us", perStepUs < ARENA_STEP_BUDGET_US);
        assertTrue("match wall time " + with + " s", with < MATCH_BUDGET_S);
    }

    /** Wall time of a 150 s physics-only match with 40 balls, with or without the arena and its 3 agents. */
    static double matchWallS(boolean arena) {
        SimWorld w = ArenaFixtures.world(41);
        ArenaFixtures.balls(w, 41, 32);
        Arena a = arena ? ArenaFixtures.standardThree(w) : null;
        assertTrue(w.balls().floorCount() >= 40);
        long start = System.nanoTime();
        ArenaFixtures.runTo(w, 150.0);
        double wallS = (System.nanoTime() - start) * 1e-9;
        if (a != null) {
            assertTrue(a.finite());
        }
        return wallS;
    }

    @Test
    public void steadyStateArenaStepsAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        Assume.assumeTrue("this JVM reports per-thread allocation", meter != null);
        SimWorld w = ArenaFixtures.world(42);
        ArenaFixtures.balls(w, 42, 32);
        ArenaFixtures.standardThree(w);
        ArenaFixtures.runTo(w, Arena.TELEOP_START_S + 5.0); // every policy active, the JIT warm
        long[] windows = new long[8];
        long bytes = meter.steadyState(() -> {
            long end = w.nowNs() + 200_000_000L;
            while (w.nowNs() < end) {
                w.advanceToNs(w.nowNs() + SimWorld.STEP_NS);
            }
        }, 8, windows);
        assertEquals("bytes per 0.2 s of world and arena steps: " + java.util.Arrays.toString(windows), 0L, bytes);
    }
}
