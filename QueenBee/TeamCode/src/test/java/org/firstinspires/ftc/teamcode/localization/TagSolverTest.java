package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

/**
 * LOCALIZATION.md 8.5: FULL and XY accuracy against the table at 1, 2, and 3 m (four UP-CELL tags, lift 0, 0.1 deg
 * angle noise); the mode by the 0.2286 m baseline; the pitch unknown absorbing a 1 deg pitch error; exactly 3
 * Gauss-Newton steps; the TagBearingFix cross-check; no-crosshair angles only.
 */
public class TagSolverTest {
    static final double DEG = Math.PI / 180.0;
    /** The red audience CELL (UP when the red HIVE is AUD UP): tags 34 to 37. */
    static final int ROW_MASK = TagMap.bit(34) | TagMap.bit(35) | TagMap.bit(36) | TagMap.bit(37);
    /** Both red CELLs: the UP row and, behind it, the DOWN row (tags 30 to 37). */
    static final int HIVE_MASK = ROW_MASK | TagMap.bit(30) | TagMap.bit(31) | TagMap.bit(32) | TagMap.bit(33);

    final CameraChain chain = CameraChain.fromConfig();
    final TagSolver solver = new TagSolver(chain);
    final TagSolver.TagObs obs = new TagSolver.TagObs();
    final TagSolver.SolveResult res = new TagSolver.SolveResult();
    final TagSolver.Noise noise = new TagSolver.Noise();
    final LocFixtures.Rig rig = new LocFixtures.Rig();

    public TagSolverTest() {
        noise.sigmaAngRad = 0.1 * DEG;
        noise.sigmaMapM = 0.005;
        noise.sigmaTimeS = 0.005;
        noise.exposureS = 0.004;
        noise.sigmaPitchRad = 0.3 * DEG;
    }

    /** A robot facing -y so the camera (yaw0 = pi) looks along +y at the row, {@code d} m short of it. */
    static double[] poseFacingRow(double d) {
        return poseViewingRow(d, Math.PI / 2);
    }

    /** A robot {@code d} m from the row's center, looking at it along field direction {@code phi}. */
    static double[] poseViewingRow(double d, double phi) {
        double[] c = new double[3];
        TagMap.center(35, true, c);
        double[] c2 = new double[3];
        TagMap.center(36, true, c2);
        double cx = 0.5 * (c[0] + c2[0]);
        return new double[] {cx - d * Math.cos(phi), c[1] - d * Math.sin(phi), LocFixtures.wrap(phi - Math.PI)};
    }

    /** RMS position and heading errors over {@code n} noisy frames at distance {@code d}. */
    double[] monteCarlo(double d, int n, TagSolver.Mode forced) {
        return monteCarlo(d, n, forced, ROW_MASK);
    }

    /**
     * The same with the tags of {@code mask}. Poses past 1.4 m from the audience row are outside the field (y below 0):
     * the solver has no field bounds, so the 8.5 table's 2 m and 3 m rows are checked from there.
     */
    double[] monteCarlo(double d, int n, TagSolver.Mode forced, int mask) {
        return monteCarlo(poseFacingRow(d), n, forced, mask);
    }

    double[] monteCarlo(double[] t, int n, TagSolver.Mode forced, int mask) {
        rig.camera.onlyMask = mask;
        rig.camera.noiseRad = 0.1 * DEG;
        rig.camera.rng = new java.util.Random(11);
        double sp = 0;
        double sh = 0;
        for (int i = 0; i < n; i++) {
            rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
            LocFixtures.observe(rig.ll, true, false, obs);
            assertTrue(obs.count >= Math.min(4, Integer.bitCount(mask)));
            TagSolver.Mode mode = forced != null ? forced : TagSolver.chooseMode(obs, 0.2286, 15);
            assertTrue(solver.solve(obs, 0, 0, t[0] + 0.03, t[1] - 0.03, t[2] + DEG, mode, 0.5 * DEG, noise, res));
            sp += (res.xM - t[0]) * (res.xM - t[0]) + (res.yM - t[1]) * (res.yM - t[1]);
            double eh = LocFixtures.wrap(res.hRad - t[2]);
            sh += eh * eh;
        }
        return new double[] {Math.sqrt(sp / n), Math.sqrt(sh / n)};
    }

    @Test
    public void fullModeIsInsideTheTableAt1To3M() {
        // the HIVEs seen obliquely (the 8 largest tags, several depths and bearings): FULL is well
        // conditioned
        // distance, position sigma, heading sigma, viewing direction
        double[][] table = {{1.0, 0.008, 0.3 * DEG, 60 * DEG}, {2.0, 0.018, 0.5 * DEG, 60 * DEG},
                {3.0, 0.040, 0.8 * DEG, 150 * DEG}};
        for (double[] row : table) {
            double[] e = monteCarlo(poseViewingRow(row[0], row[3]), 200, null, 0);
            assertEquals("mode at " + row[0] + " m, " + obs.count + " tags", TagSolver.Mode.FULL, res.mode);
            assertTrue("position rms " + e[0] + " at " + row[0] + " m", e[0] <= row[1]);
            assertTrue("heading rms " + Math.toDegrees(e[1]) + " at " + row[0] + " m", e[1] <= row[2]);
        }
    }

    @Test
    public void xyModeIsInsideTheTablePositionColumn() {
        // one row face-on, the heading held by a 0.5 deg prior (started 1 deg off): position within the table
        double[][] table = {{1.0, 0.008}, {2.0, 0.018}, {3.0, 0.040}};
        for (double[] row : table) {
            double[] e = monteCarlo(row[0], 200, TagSolver.Mode.XY);
            assertEquals(TagSolver.Mode.XY, res.mode);
            assertTrue("position rms " + e[0] + " at " + row[0] + " m", e[0] <= row[1] + row[0] * 0.5 * DEG);
        }
    }

    @Test
    public void anIllConditionedFullSolveIsReportedAsXy() {
        // one row face-on at 2 m: a sideways shift and a turn look alike, so FULL's heading sigma is large
        noise.fullMaxHeadSigmaRad = 1.0 * DEG;
        monteCarlo(2.0, 1, null);
        assertEquals(TagSolver.Mode.XY, res.mode);
        noise.fullMaxHeadSigmaRad = Double.POSITIVE_INFINITY;
        monteCarlo(2.0, 1, null);
        assertEquals(TagSolver.Mode.FULL, res.mode);
    }

    @Test
    public void theModeFollowsTheBaseline() {
        rig.camera.onlyMask = TagMap.bit(35) | TagMap.bit(36); // the inner pair: closer than the FULL baseline
        double[] t = poseFacingRow(1.5);
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        assertEquals(2, obs.count);
        assertEquals(TagSolver.Mode.XY, TagSolver.chooseMode(obs, 0.2286, 15));
        rig.camera.onlyMask = TagMap.bit(34) | TagMap.bit(36); // outer and inner across the center: 254 mm
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        assertEquals(TagSolver.Mode.FULL, TagSolver.chooseMode(obs, 0.2286, 15));
        assertEquals(TagSolver.Mode.XY, TagSolver.chooseMode(obs, 0.2286, 1e6)); // a tag under the pixel minimum
        rig.camera.onlyMask = TagMap.bit(35);
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        assertEquals(TagSolver.Mode.XY, TagSolver.chooseMode(obs, 0.2286, 15));
    }

    @Test
    public void thePitchUnknownAbsorbsAOneDegreePitchError() {
        double[] t = poseFacingRow(2.0);
        rig.camera.onlyMask = ROW_MASK;
        rig.camera.pitchError = 1.0 * DEG;
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        noise.sigmaPitchRad = 0.3 * DEG + 1.5 * DEG; // the loosest prior (1 g)
        assertTrue(solver.solve(obs, 0, 0, t[0], t[1], t[2], TagSolver.Mode.FULL, DEG, noise, res));
        double withUnknown = Math.hypot(res.xM - t[0], res.yM - t[1]);
        noise.sigmaPitchRad = 1e-6; // pitch pinned: the elevation turns the pitch error into range
        assertTrue(solver.solve(obs, 0, 0, t[0], t[1], t[2], TagSolver.Mode.FULL, DEG, noise, res));
        double pinned = Math.hypot(res.xM - t[0], res.yM - t[1]);
        assertTrue("with the unknown " + withUnknown + ", pinned " + pinned, withUnknown < 0.5 * pinned);
        assertTrue(withUnknown < 0.040);
    }

    @Test
    public void alwaysExactlyThreeIterations() {
        double[] t = poseFacingRow(1.0);
        rig.camera.onlyMask = 0;
        rig.camera.render(rig.ll, LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        assertTrue(obs.count <= TagSolver.MAX_TAGS);
        for (double err : new double[] {0.0, 0.01, 0.2}) {
            assertTrue(solver.solve(obs, 0, 0, LocFixtures.VIEW[0] + err, LocFixtures.VIEW[1], LocFixtures.VIEW[2],
                    TagSolver.Mode.FULL, DEG, noise, res));
            assertEquals(TagSolver.ITERATIONS, solver.lastIterations());
            assertEquals(3, res.iterations);
        }
        assertNotNull(t);
    }

    @Test
    public void crossCheckWithTagBearingFix() {
        // exact angles, known heading: the bearing-line crossing is the lens point the solve implies
        double[] t = poseFacingRow(1.5);
        rig.camera.onlyMask = ROW_MASK;
        rig.camera.noiseRad = 0;
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        LocFixtures.observe(rig.ll, true, false, obs);
        assertTrue(solver.solve(obs, 0, 0, t[0] + 0.02, t[1] + 0.02, t[2], TagSolver.Mode.FULL, DEG, noise, res));
        CameraChain.CamPose cam = new CameraChain.CamPose();
        chain.cameraInField(res.xM, res.yM, res.hRad, 0, 0, 0, cam);
        List<double[]> pts = new ArrayList<>();
        List<Double> bearings = new ArrayList<>();
        for (int i = 0; i < obs.count; i++) {
            // the camera-frame ray of (tx, ty) turned into the field (no roll): its horizontal bearing
            double vx = 1.0;
            double vy = -Math.tan(obs.txRad[i]);
            double vz = Math.tan(obs.tyRad[i]);
            double fx = cam.r[0] * vx + cam.r[1] * vy + cam.r[2] * vz;
            double fy = cam.r[3] * vx + cam.r[4] * vy + cam.r[5] * vz;
            pts.add(new double[] {obs.pxM[i] / 0.0254, obs.pyM[i] / 0.0254});
            bearings.add(Math.atan2(fy, fx));
        }
        TagBearingFix.Result fix = TagBearingFix.solve(pts, bearings, 2 * DEG);
        assertNotNull(fix);
        assertEquals(cam.xM, fix.x * 0.0254, 0.002);
        assertEquals(cam.yM, fix.y * 0.0254, 0.002);
    }

    @Test
    public void onlyNoCrosshairAnglesAreUsed() {
        // a crosshair offset in txDeg and tyDeg must not move the solve: only txNcDeg and tyNcDeg feed it
        double[] t = poseFacingRow(1.5);
        rig.camera.onlyMask = ROW_MASK;
        rig.camera.noiseRad = 0;
        rig.camera.render(rig.ll, t[0], t[1], t[2], 0, 0, true, false);
        for (int i = 0; i < rig.ll.tagCount; i++) {
            rig.ll.txDeg[i] += 3.0;
            rig.ll.tyDeg[i] -= 2.0;
        }
        LocFixtures.observe(rig.ll, true, false, obs);
        assertTrue(solver.solve(obs, 0, 0, t[0], t[1], t[2], TagSolver.Mode.FULL, DEG, noise, res));
        assertEquals(t[0], res.xM, 0.001);
        assertEquals(t[1], res.yM, 0.001);
    }
}
