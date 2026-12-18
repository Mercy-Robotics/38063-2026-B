package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.budget.HubFactor;
import org.junit.Test;

/**
 * AUTONOMY.md 3 rule 2: the world step (with the webcam request) costs at most 0.15 ms p95 per loop on the hub, so the
 * laptop limit is 0.15 ms over {@link HubFactor} (family OTHER; F = 8 [est] until FL-03). The tape is busy (a frame
 * every other loop with balls, robots, signs, free space, and FLOWER checks). {@code qb.timing}: {@code strict} (the
 * limit), {@code ci} (3x), {@code report} (never fails), as {@code CpuBudgetTest}; best of 3 passes.
 */
public class WorldBudgetTest {
    private static final double HUB_MS = 0.15;
    private static final int WARM_UP = 6_000;
    private static final int LOOPS = 4_000;
    private static final int PASSES = 3;

    @Test
    public void theWorldStepStaysInsideItsBudget() {
        String m = System.getProperty("qb.timing", "strict");
        String mode = "ci".equals(m) || "report".equals(m) ? m : "strict";
        double margin = "ci".equals(mode) ? 3.0 : 1.0;
        HubFactor f = HubFactor.load();
        double limitNs = HUB_MS * 1e6 / f.f(HubFactor.Family.OTHER);
        WorldTape tape = new WorldTape(2_000, 71);
        tape.play(WARM_UP);
        long[] ns = new long[LOOPS];
        long p50 = Long.MAX_VALUE;
        long p95 = Long.MAX_VALUE;
        for (int pass = 0; pass < PASSES; pass++) {
            for (int k = 0; k < LOOPS; k++) {
                tape.prepare();
                long t0 = System.nanoTime();
                tape.run();
                ns[k] = System.nanoTime() - t0;
            }
            Arrays.sort(ns);
            if (ns[(int) (LOOPS * 0.95)] < p95) {
                p50 = ns[LOOPS / 2];
                p95 = ns[(int) (LOOPS * 0.95)];
            }
        }
        String line = String.format(Locale.ROOT,
                "WORLD-CPU world step (6), best of 3: p50 %.1f us, p95 %.1f us, limit %.1f us (%s, %s)", p50 / 1e3,
                p95 / 1e3, limitNs * margin / 1e3, mode, f.source);
        System.out.println(line);
        if (!"report".equals(mode)) {
            assertTrue(line, p95 <= limitNs * margin);
        }
    }
}
