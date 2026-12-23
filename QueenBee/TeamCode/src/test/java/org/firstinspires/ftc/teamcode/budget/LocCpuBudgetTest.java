package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.localization.LocFixtures;

/** The fusion step's compute budget in its worst case: a camera frame every loop and every source on. */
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
        long[] best = BudgetHarness.bestPass(b::prepare, b::run, LOOPS, PASSES);
        String line = String.format(Locale.ROOT, "LOC-CPU fusion (5), best of 3: p50 %.1f us, p95 %.1f us, limit %.1f us (%s, %s)",
                best[0] / 1e3, best[1] / 1e3, limitNs * margin / 1e3, mode, f.source);
        System.out.println(line);
        if (!"report".equals(mode)) {
            assertTrue(line, best[1] <= limitNs * margin);
        }
    }
}
