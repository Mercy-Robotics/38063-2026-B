package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * LOCALIZATION.md 8.3 (M3-PLAN.md 1.1): a fix 60 ms old, taken while the robot turns at 180 deg/s and the turret at
 * 300 deg/s, is solved at its capture time from the odometry and mechanism histories (100 Hz samples, interpolated)
 * within 2 mm and 0.1 deg of the truth at capture.
 */
public class CaptureTimeTest {
    private static final double DEG = Math.PI / 180.0;
    private static final long MS = 1_000_000L;

    @Test
    public void aSixtyMillisecondOldFixLandsAtItsCaptureTime() {
        OdomHistory oh = new OdomHistory();
        MechanismHistory mh = new MechanismHistory();
        double omega = 180 * DEG;
        double psiDot = -300 * DEG;
        double x = LocFixtures.VIEW[0];
        double y = LocFixtures.VIEW[1];
        long t0 = 1_000_000_000L;
        long now = t0 + 200 * MS;
        long tCap = now - 60 * MS - 3 * MS; // between two samples
        // heading and turret chosen so the camera looks along -x at the capture time
        double psiCap = -0.2;
        double hCap = -psiCap;
        for (long t = t0; t <= now; t += 10 * MS) {
            double dt = (t - tCap) * 1e-9;
            oh.push(t, x, y, LocFixtures.wrap(hCap + omega * dt));
            mh.push(t, psiCap + psiDot * dt, 0.05, true, true);
        }
        double[] odo = new double[3];
        MechanismHistory.MechSample m = new MechanismHistory.MechSample();
        assertTrue(oh.sample(tCap, odo));
        assertTrue(mh.sample(tCap, m));
        assertEquals(hCap, odo[2], 1e-9);
        assertEquals(psiCap, m.turretRad, 1e-9);

        LocFixtures.Camera cam = new LocFixtures.Camera();
        org.firstinspires.ftc.teamcode.io.LimelightInputs ll = new org.firstinspires.ftc.teamcode.io.LimelightInputs();
        cam.render(ll, x, y, hCap, psiCap, 0.05, true, false);
        TagSolver.TagObs obs = new TagSolver.TagObs();
        LocFixtures.observe(ll, true, false, obs);
        TagSolver solver = new TagSolver(CameraChain.fromConfig());
        TagSolver.Noise noise = new TagSolver.Noise();
        noise.sigmaAngRad = 0.1 * DEG;
        noise.sigmaMapM = 0.005;
        noise.sigmaTimeS = 0.005;
        noise.exposureS = 0.004;
        noise.sigmaPitchRad = 0.3 * DEG;
        noise.omegaCamRadPerS = omega + psiDot;
        TagSolver.SolveResult res = new TagSolver.SolveResult();
        assertTrue(solver.solve(obs, m.turretRad, m.liftM, odo[0] + 0.03, odo[1] - 0.02, odo[2], TagSolver.Mode.FULL,
                DEG, noise, res));
        assertEquals(x, res.xM, 0.002);
        assertEquals(y, res.yM, 0.002);
        assertEquals(0.0, LocFixtures.wrap(res.hRad - hCap), 0.1 * DEG);
        // the pose now differs by 12.6 deg of turn: using it instead of the capture pose would be far off
        assertEquals(omega * 0.063, LocFixtures.wrap(oh.unwrappedHeadingRad(now) - hCap), 1e-9);
    }
}
