package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** SHADOW and APPLY agree within 1 mm and 0.05 deg on the 20 {@code LocSimTest} seeds. */
public class ModeCompareTest {
    /** The match length here (s): the full 160 s nightly, 40 s in the PR set. */
    static double runS() {
        return LocTruth.nightly() ? LocScenarios.LOC_MATCH_S : 40.0;
    }

    @Test
    public void shadowAndApplyAgreeEveryLoopOnTheLocSimSeeds() {
        for (long seed = 1; seed <= LocSimTest.SEEDS; seed++) {
            final long s = seed;
            ModeCompare mc = new ModeCompare(mode -> LocScenarios.locMatch(s, new SimKineticPort(), mode));
            mc.runAuto(runS());
            String what = "seed " + seed + ": " + mc.summary();
            LocSimGate.applyGate(what, mc.maxPosDiffM <= ModeCompare.POS_TOL_M
                    && mc.maxHeadDiffRad <= ModeCompare.HEAD_TOL_RAD && mc.firstOverLoop == -1L);
            assertEquals(what, 0L, mc.rangeAndFoldLoops);
            if (!LocTruth.nightly()) { // the ratchet was measured on the 40 s PR run
                LocSimGate.ratchet(what, "modeCompareMaxPosM", mc.maxPosDiffM);
                LocSimGate.ratchet(what, "modeCompareMaxHeadDeg", StrictMath.toDegrees(mc.maxHeadDiffRad));
            }
        }
    }
}
