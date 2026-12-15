package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;

import org.junit.Test;

/**
 * Solve-and-check time (SHOT-PHYSICS.md 14; M4-PLAN.md 1.1): p95 of one {@code MovingShotSolver.step} over the
 * scripted loops of {@link ShotZeroAllocTest.Bench} (cold starts, the UNKNOWN head, camera aim, the cross-check) is at
 * most 125 us on a laptop. {@code qb.timing}: {@code strict} (125 us), {@code ci} (375 us), {@code report} (never fails),
 * as the CPU budget tests; the best of {@link #PASSES} timed passes counts.
 */
public class ShotSolveTimingTest {
    private static final double LAPTOP_P95_US = 125.0;
    private static final double CI_P95_US = 375.0;
    private static final int WARM_UP = 3_000;
    private static final int LOOPS = 2_000;
    private static final int PASSES = 3;

    @Test
    public void p95InsideTheBudget() {
        String m = System.getProperty("qb.timing", "strict");
        String mode = "ci".equals(m) || "report".equals(m) ? m : "strict";
        double limitUs = "ci".equals(mode) ? CI_P95_US : LAPTOP_P95_US;
        ShotZeroAllocTest.Bench b = new ShotZeroAllocTest.Bench();
        b.loops(WARM_UP);
        long[] ns = new long[LOOPS];
        long p50 = Long.MAX_VALUE;
        long p95 = Long.MAX_VALUE;
        int feasible = 0;
        for (int pass = 0; pass < PASSES; pass++) {
            for (int k = 0; k < LOOPS; k++) {
                b.prepare();
                long t0 = System.nanoTime();
                b.run();
                ns[k] = System.nanoTime() - t0;
                feasible += b.r.sol.feasible ? 1 : 0;
                b.finish();
            }
            Arrays.sort(ns);
            if (ns[(int) (LOOPS * 0.95)] < p95) {
                p50 = ns[LOOPS / 2];
                p95 = ns[(int) (LOOPS * 0.95)];
            }
        }
        String line = String.format(Locale.ROOT, "SHOT-SOLVE timing, best of %d: p50 %.1f us, p95 %.1f us, limit %.1f us (%s)",
                PASSES, p50 / 1e3, p95 / 1e3, limitUs, mode);
        System.out.println(line);
        assertTrue("the script solves: " + feasible, feasible > PASSES * LOOPS / 2);
        if (!"report".equals(mode)) {
            assertTrue(line, p95 <= limitUs * 1e3);
        }
    }
}
