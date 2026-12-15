package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 12.3 item 1 (M3-PLAN.md G19): on the 20 {@code LocSimTest} seeds, SHADOW and APPLY run side by side
 * ({@link ModeCompare}); the best poses agree within 1 mm and 0.05 deg at every loop, and no APPLY loop lands a range
 * update and a folded correction together. The golden-log half (replay in both modes) is CORE's. Gated until CORE
 * phase B ({@code LocSimGate.WIRED}, G15).
 */
public class ModeCompareTest {
    /** The match length here (s): the full 160 s nightly, 40 s in the PR set. */
    static double runS() {
        return LocTruth.nightly() ? Scenarios.LOC_MATCH_S : 40.0;
    }

    @Before
    public void gate() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
    }

    @Test
    public void shadowAndApplyAgreeEveryLoopOnTheLocSimSeeds() {
        Assume.assumeTrue("QbTuning.Loc.EST_MODE exists", MatchRunner.hasEstMode());
        for (long seed = 1; seed <= LocSimTest.SEEDS; seed++) {
            final long s = seed;
            ModeCompare mc = new ModeCompare(mode -> Scenarios.locMatch(s, new SimKineticPort(), mode));
            mc.runAuto(runS());
            String what = "seed " + seed + ": " + mc.summary();
            assertTrue(what, mc.modeSignals);
            LocSimGate.applyGate(what, mc.maxPosDiffM <= ModeCompare.POS_TOL_M
                    && mc.maxHeadDiffRad <= ModeCompare.HEAD_TOL_RAD && mc.firstOverLoop == -1L);
            assertEquals(what, 0L, mc.rangeAndFoldLoops);
            if (!LocTruth.nightly()) { // the ratchet was measured on the 40 s PR run (M3 review)
                LocSimGate.ratchet(what, "modeCompareMaxPosM", mc.maxPosDiffM);
                LocSimGate.ratchet(what, "modeCompareMaxHeadDeg", StrictMath.toDegrees(mc.maxHeadDiffRad));
            }
        }
    }
}
