package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The hit-or-miss enumeration's known answers (AUTO-PLANNER.md 7.1, 7.2; POLLEN 0.85, NECTAR 0.80). */
public class VolleyModelTest {
    final PlannerConfig cfg = PlannerConfig.defaults();
    final VolleyModel v = new VolleyModel();
    final double[] pmf = new double[VolleyModel.BINS];
    final double[] out = new double[VolleyModel.BINS];

    @Test
    public void theStartingCellAndThreePollen() {
        VolleyModel.delta(pmf, 15);
        v.volley(pmf, 3, 0, 3, 0.85, 0.80, cfg, false, out);
        assertEquals(0.614, v.pTip, 0.001);
        assertEquals(3, v.fired);
    }

    @Test
    public void theStartingCellAndFourPollen() {
        VolleyModel.delta(pmf, 15);
        v.volley(pmf, 4, 0, 4, 0.85, 0.80, cfg, false, out);
        assertEquals(0.890, v.pTip, 0.001);
    }

    @Test
    public void anEmptyCellWithFourBankedThenFourMore() {
        VolleyModel.delta(pmf, 0);
        v.volley(pmf, 4, 0, 4, 0.85, 0.80, cfg, false, out);
        assertEquals(0.0, v.pTip, 1e-12);
        v.volley(out, 4, 0, 4, 0.85, 0.80, cfg, false, pmf);
        assertEquals(0.273, v.pTip, 0.001);
    }

    @Test
    public void thePauseRuleKeepsBallsOnceATipIsLikely() {
        VolleyModel.delta(pmf, 15);
        v.volley(pmf, 4, 0, 4, 1.0, 1.0, cfg, true, out);
        assertEquals("sure hits: the third ball tips, the fourth stays", 3, v.fired);
        assertEquals(1.0, v.pTip, 1e-9);
    }

    @Test
    public void theUntippedPosteriorIsNormalized() {
        VolleyModel.delta(pmf, 0);
        v.volley(pmf, 2, 0, 2, 0.85, 0.80, cfg, false, out);
        double sum = 0.0;
        for (double p : out) {
            sum += p;
        }
        assertEquals(1.0, sum, 1e-9);
        assertTrue(VolleyModel.meanEq(out) > 1.0);
    }

    @Test
    public void eqToTipFromTheStart() {
        VolleyModel.delta(pmf, 15);
        assertEquals(3.0, VolleyModel.eqToTip(pmf, cfg), 1e-9);
    }
}
