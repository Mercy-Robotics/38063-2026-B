package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** With exact inputs the solve recovers the pose at every turret angle and lift height (the robot turns against the turret). */
public class TagUpdateGeometryTest {
    private static final double DEG = Math.PI / 180.0;

    @Test
    public void recoversTheKnownPoseAtEveryTurretAngleAndLiftHeight() {
        CameraChain chain = CameraChain.fromConfig();
        TagSolver solver = new TagSolver(chain);
        TagSolver.TagObs obs = new TagSolver.TagObs();
        TagSolver.SolveResult res = new TagSolver.SolveResult();
        TagSolver.Noise noise = LocFixtures.tagNoise();
        LocFixtures.Rig rig = new LocFixtures.Rig();
        int solves = 0;
        for (int deg = -190; deg <= 190; deg += 10) {
            for (double lift : new double[] {0.0, 0.075, 0.150}) {
                double psi = deg * DEG;
                double h = LocFixtures.wrap(-psi); // the camera keeps looking along -x
                double x = LocFixtures.VIEW[0];
                double y = LocFixtures.VIEW[1];
                rig.camera.render(rig.ll, x, y, h, psi, lift, true, false);
                LocFixtures.observe(rig.ll, true, false, obs);
                assertTrue("tags at " + deg, obs.count >= 2);
                TagSolver.Mode mode = TagSolver.chooseMode(obs, 0.2286, 15);
                assertEquals(TagSolver.Mode.FULL, mode);
                assertTrue(solver.solve(obs, psi, lift, x + 0.04, y - 0.03, h + 1.5 * DEG, mode, 2 * DEG, noise, res));
                assertEquals("x at " + deg + ", " + lift, x, res.xM, 0.001);
                assertEquals("y at " + deg + ", " + lift, y, res.yM, 0.001);
                assertEquals("h at " + deg + ", " + lift, 0.0, LocFixtures.wrap(res.hRad - h), 0.05 * DEG);
                solves++;
            }
        }
        assertEquals(39 * 3, solves);
    }
}
