package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The hard case of LOCALIZATION.md 8.5 (championship L12): the four tags of a CELL in one row at 3 m, a 1 deg pitch
 * error, and the loosest pitch prior. The solve stays inside the table's 3 m row (40 mm, 0.8 deg) or reports XY mode.
 */
public class TagSolverCollinearTest {
    private static final double DEG = Math.PI / 180.0;

    @Test
    public void theRowAtThreeMetersStaysInBandOrFallsBackToXy() {
        TagSolverTest t = new TagSolverTest();
        double[] pose = TagSolverTest.poseFacingRow(3.0);
        t.rig.camera.onlyMask = TagSolverTest.ROW_MASK;
        t.rig.camera.pitchError = 1.0 * DEG;
        t.rig.camera.noiseRad = 0.1 * DEG;
        t.noise.sigmaPitchRad = 0.3 * DEG + 1.5 * DEG;
        t.noise.fullMaxHeadSigmaRad = new TagUpdate.Params().fullMaxHeadSigmaRad;
        double sp = 0;
        double sh = 0;
        int full = 0;
        int n = 100;
        for (int i = 0; i < n; i++) {
            t.rig.camera.render(t.rig.ll, pose[0], pose[1], pose[2], 0, 0, true, false);
            LocFixtures.observe(t.rig.ll, true, false, t.obs);
            TagSolver.Mode mode = TagSolver.chooseMode(t.obs, 0.2286, 15);
            assertTrue(t.solver.solve(t.obs, 0, 0, pose[0] + 0.05, pose[1] - 0.05, pose[2] + DEG, mode, DEG,
                    t.noise, t.res));
            if (t.res.mode == TagSolver.Mode.FULL) {
                full++;
                sp += Math.pow(t.res.xM - pose[0], 2) + Math.pow(t.res.yM - pose[1], 2);
                sh += Math.pow(LocFixtures.wrap(t.res.hRad - pose[2]), 2);
            }
        }
        if (full > 0) {
            assertTrue("position rms " + Math.sqrt(sp / full), Math.sqrt(sp / full) <= 0.040);
            assertTrue("heading rms " + Math.toDegrees(Math.sqrt(sh / full)), Math.sqrt(sh / full) <= 0.8 * DEG);
        }
    }
}
