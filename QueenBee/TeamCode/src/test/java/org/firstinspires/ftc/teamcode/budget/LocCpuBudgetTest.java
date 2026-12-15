package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.localization.LocFixtures;
import org.junit.Test;

/**
 * ARCHITECTURE.md 5.7 and TEST-PLAN.md 3.3 for step 5 alone: the fusion budget is 0.3 ms p95 on the hub, so the laptop
 * limit is 0.3 ms over {@link HubFactor} (family FUSION; F = 8 [est] until FL-03). The scenario is the worst case (a
 * frame every loop, every source on). {@code qb.timing}: {@code strict} (the limit), {@code ci} (3x), {@code report}
 * (never fails), as {@link CpuBudgetTest}. The figure is the best of {@link #PASSES} timed passes, so a machine busy with
 * another build during one pass does not fail the gate (M3 review finding 10); a real regression is slow in every pass.
 */
public class LocCpuBudgetTest {
    private static final double HUB_MS = 0.3;
    private static final int WARM_UP = 5_000;
    private static final int LOOPS = 5_000;
    private static final int PASSES = 3;

    @Test
    public void stepFiveStaysInsideTheFusionBudget() {
        String mode = CpuBudgetTest.mode();
        double margin = CpuBudgetTest.margin(mode);
        HubFactor f = HubFactor.load();
        double limitNs = HUB_MS * 1e6 / f.f(HubFactor.Family.FUSION);
        LocFixtures.Bench b = new LocFixtures.Bench();
        b.warm(WARM_UP);
        long[] ns = new long[LOOPS];
        long p50 = Long.MAX_VALUE;
        long p95 = Long.MAX_VALUE;
        for (int pass = 0; pass < PASSES; pass++) {
            for (int k = 0; k < LOOPS; k++) {
                b.prepare();
                long t0 = System.nanoTime();
                b.run();
                ns[k] = System.nanoTime() - t0;
            }
            Arrays.sort(ns);
            if (ns[(int) (LOOPS * 0.95)] < p95) {
                p50 = ns[LOOPS / 2];
                p95 = ns[(int) (LOOPS * 0.95)];
            }
        }
        String line = String.format(Locale.ROOT, "LOC-CPU fusion (5), best of 3: p50 %.1f us, p95 %.1f us, limit %.1f us (%s, %s)",
                p50 / 1e3, p95 / 1e3, limitNs * margin / 1e3, mode, f.source);
        System.out.println(line);
        if (!"report".equals(mode)) {
            assertTrue(line, p95 <= limitNs * margin);
        }
    }
}
