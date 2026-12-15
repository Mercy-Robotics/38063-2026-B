package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Cross-check of the surface-based vector method against an independent Newton solve (M4-PLAN.md 1.1): for the
 * solver's release point, ground elevation, and spin, {@link NewtonFlightTimeSolver} finds the ground launch velocity
 * that hits the aim with a fine RK4 step; the solver's ground launch velocity, flown the same way, crosses the plane
 * within 1 cm of the aim, and its flight time agrees.
 */
public class MovingShotNewtonCrossCheckTest {
    @Test
    public void solverAgreesWithNewtonWithinOneCentimeter() {
        int checked = 0;
        for (int i = 0; i < 40; i++) {
            double[] c = MovingShotGalileanTest.testCase(i * 5);
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(c[0], c[1], c[2])
                    .moving(c[3] * Math.cos(c[4]), c[3] * Math.sin(c[4]), c[5]);
            ShotSolution s = r.settleLoops(2);
            if (!s.feasible) {
                continue;
            }
            checked++;
            // the spin the solver flies: backspin about the shooter's horizontal axis
            double heading = r.solver.relRobotTheta + Math.PI + s.turretRad + r.p.dpsiRad;
            double spin = new LaunchModel(r.p, ShotFixtures.pollen(), ShotFixtures.nectar())
                    .spinRadPerS(ShotParams.POLLEN, s.wheelRadPerS);
            double wx = spin * Math.sin(heading);
            double wy = -spin * Math.cos(heading);
            ShotTarget t = r.in.target;
            double vg = Math.sqrt(s.launchVx * s.launchVx + s.launchVy * s.launchVy + s.launchVz * s.launchVz);
            double phi = Math.atan2(s.launchVy, s.launchVx);
            NewtonFlightTimeSolver n = new NewtonFlightTimeSolver(ShotFixtures.pollen(), ShotFixtures.air(), 0.0005);
            assertTrue("Newton case " + i, n.solve(s.releaseX, s.releaseY, s.releaseZ, s.thetaGRad, vg, phi, wx, wy,
                    0.0, t.aim.x, t.aim.y, t.aim.z, t.normal.x, t.normal.y, t.normal.z));
            // the solver's velocity flown with the same fine step
            FlightModel f = new FlightModel(ShotFixtures.pollen(), ShotFixtures.air(), 0.0005, 4000);
            f.setRecordHistory(false);
            f.setLaunch(s.releaseX, s.releaseY, s.releaseZ, s.launchVx, s.launchVy, s.launchVz, wx, wy, 0.0);
            Crossing x = new Crossing();
            assertTrue(f.runToPlane(t.aim, t.normal, 2.0, x));
            double miss = Math.sqrt(sq(x.x - t.aim.x) + sq(x.y - t.aim.y) + sq(x.z - t.aim.z));
            assertTrue("case " + i + " misses by " + miss, miss < 0.01);
            assertEquals("flight time case " + i, n.tofS, x.tS, 0.01);
            double du = Math.sqrt(sq(n.vx - s.launchVx) + sq(n.vy - s.launchVy) + sq(n.vz - s.launchVz));
            assertTrue("velocity differs by " + du, du * n.tofS < 0.01);
        }
        assertTrue("checked " + checked, checked >= 30);
    }

    private static double sq(double x) {
        return x * x;
    }
}
