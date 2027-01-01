package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/** The predicted release state against a finely integrated truth with constant body-frame drive and yaw. */
public class ReleasePredictionTest {
    @Test
    public void tauFromTheLoggedTiming() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.in.readToWriteS = 0.017;
        r.in.pwmFrameS = 0.02;
        r.loop();
        assertEquals(0.017 + r.p.cmdToReleaseS(ShotParams.POLLEN) + 0.01, r.solver.release.tauS, 1e-12);
        // no frame logged: the servo frame default
        r.in.pwmFrameS = 0.0;
        r.loop();
        assertEquals(0.017 + r.p.cmdToReleaseS(ShotParams.POLLEN) + 0.5 * r.p.servoFrameS, r.solver.release.tauS, 1e-12);
    }

    @Test
    public void robotAndReleasePointWithinAMillimeter() {
        double[][] cases = {
            // body forward speed, body left speed, yaw rate, heading
            {0.5, 0.0, 0.0, 0.3},
            {0.0, 0.5, 0.0, 1.2},
            {0.4, -0.2, 1.0, -0.6},
            {0.3, 0.3, -1.5, 2.5},
            {0.0, 0.0, 1.5, 0.0},
        };
        for (double[] c : cases) {
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.2, 0.1, c[3]);
            double th = c[3];
            double ct = Math.cos(th);
            double st = Math.sin(th);
            double vx = ct * c[0] - st * c[1];
            double vy = st * c[0] + ct * c[1];
            double w = c[2];
            r.in.vxMps = vx;
            r.in.vyMps = vy;
            r.in.omegaRadPerS = w;
            r.in.axMps2 = -w * vy; // the turn's acceleration (omega z x v)
            r.in.ayMps2 = w * vx;
            r.settleLoops(2);
            double tau = r.solver.release.tauS;
            int n = 20000;
            double dt = tau / n;
            double x = r.in.xM;
            double y = r.in.yM;
            double a = th;
            for (int i = 0; i < n; i++) {
                double am = a + 0.5 * w * dt;
                x += (Math.cos(am) * c[0] - Math.sin(am) * c[1]) * dt;
                y += (Math.sin(am) * c[0] + Math.cos(am) * c[1]) * dt;
                a += w * dt;
            }
            assertEquals(x, r.solver.release.x, 0.001);
            assertEquals(y, r.solver.release.y, 0.001);
            assertEquals(a, r.solver.release.theta, 1e-9);
            ShotSolution s = r.sol;
            assertTrue(s.feasible);
            Vec3 p = new Vec3();
            ReleaseGeometry.pointInField(x, y, a, s.turretRad - s.nudgePsi, s.hoodRad, r.in.liftM,
                    ShotParams.POLLEN, p);
            double e = Math.sqrt(sq(p.x - s.releaseX) + sq(p.y - s.releaseY) + sq(p.z - s.releaseZ));
            assertTrue("release point off by " + e, e < 0.001);
        }
    }

    private static ShotSolution moving(double vx, double ax) {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.in.vxMps = vx; // across the shot
        r.in.axMps2 = ax;
        r.settleLoops(20);
        assertTrue(r.sol.feasible);
        return r.sol;
    }

    @Test
    public void brakingEndsAtRestAndDoesNotTurnAround() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.in.vxMps = 0.15;
        r.in.axMps2 = -1.0;
        r.settleLoops(2);
        assertTrue(r.solver.release.tauS > 0.15);
        assertEquals(0.0, r.solver.release.vx, 0.0);
        assertEquals("v^2 / 2a", r.in.xM + 0.01125, r.solver.release.x, 1e-9);
        r.in.axMps2 = -0.2; // still rolls at the release
        r.settleLoops(2);
        assertEquals(0.15 - 0.2 * (r.solver.release.tauS + r.p.velTauS), r.solver.release.vx, 1e-9);
    }

    /** The turret waits at the angle for the stop. The permit comes early only if the robot really is at rest at the release. */
    @Test
    public void aSlowerStopThanPlannedRefusesTheEarlyPermit() {
        ShotParams p = FireGateTest.params();
        ShotInputs in = FireGateTest.healthy();
        ShotSolution stop = moving(0.15, -1.0);
        in.turretRad = stop.turretRad;
        ShotSolution s = FireGateTest.solution(in);
        assertTrue(FireGateTest.eval(p, in, s, FireMode.AIM_ASSIST).permit);
        s.turretRad = moving(0.15, 0.0).turretRad; // pushed, or the wheels slip: no braking
        FireGateTest.assertOnly(FireGateTest.eval(p, in, s, FireMode.AIM_ASSIST), FireReason.TURRET_OFF_TARGET, FireReasons.SUB_NONE);
    }

    private static double sq(double v) {
        return v * v;
    }
}
