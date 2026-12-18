package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.budget.HubFactor;
import org.junit.Test;

import java.util.Arrays;
import java.util.Locale;

/**
 * AUTO-PLANNER.md 15 and AUTONOMY.md 10, in the style of {@code WorkerBudgetTest}: one search at the default depth 3 and
 * 6 candidates, over a set of AUTO, TELEOP, and ENDGAME states, timed on the laptop and scaled by {@link HubFactor}
 * (PLANNER family). The gate: the hub estimate of the p95 search is at most 150 ms (a fresh plan inside the time the
 * robot takes to finish a short leg; the worker runs it off the loop thread or in 8-chunk slices).
 */
public class PlannerBudgetTest {
    static final double GATE_MS = 150.0;
    static final int RUNS = 40;

    @Test
    public void p95SearchFitsTheHubBudget() {
        HubFactor f = HubFactor.load();
        double factor = f.f(HubFactor.Family.PLANNER);
        PlannerConfig cfg = PlannerConfig.defaults();
        assertTrue(cfg.maxDepth == 3 && cfg.maxCandidates == 6);
        TimingModel tm = new TimingModel(new DetourLegTimes(LegTimes.STRAIGHT));
        HorizonSearch hs = new HorizonSearch();
        PlanResult out = new PlanResult();
        WorldSnapshot[] states = PlannerDeterminismTest.states(cfg);
        for (int w = 0; w < 30; w++) {
            for (WorldSnapshot s : states) {
                hs.search(s, cfg, tm, out);
            }
        }
        long[] ns = new long[RUNS * states.length];
        int k = 0;
        int maxNodes = 0;
        for (int r = 0; r < RUNS; r++) {
            for (WorldSnapshot s : states) {
                long t0 = System.nanoTime();
                hs.search(s, cfg, tm, out);
                ns[k++] = System.nanoTime() - t0;
                maxNodes = Math.max(maxNodes, hs.nodes);
            }
        }
        Arrays.sort(ns);
        double p50 = ns[ns.length / 2] / 1e6;
        double p95 = ns[(int) (ns.length * 0.95)] / 1e6;
        double max = ns[ns.length - 1] / 1e6;
        System.out.println(String.format(Locale.ROOT,
                "PLANNER search (%s): laptop p50 %.3f ms, p95 %.3f ms, max %.3f ms, nodes max %d; hub est p95 %.1f ms"
                        + " (factor %.1f, gate %.0f ms)", f.source, p50, p95, max, maxNodes, p95 * factor, factor,
                GATE_MS));
        assertTrue("hub p95 " + p95 * factor + " ms", p95 * factor <= GATE_MS);
        assertTrue("the node pool bounds the work", maxNodes <= cfg.maxNodes);
    }
}
