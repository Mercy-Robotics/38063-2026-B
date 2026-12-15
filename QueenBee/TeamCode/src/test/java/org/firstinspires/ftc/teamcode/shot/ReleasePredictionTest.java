package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * Release prediction (SHOT-PHYSICS.md 9.3 steps 1 and 2, 10.2; M4-PLAN.md 1.1): tau = the logged readToWriteS plus
 * CMD_TO_RELEASE plus half a PWM frame; the robot at release from the velocity and acceleration over tau matches a
 * finely integrated truth (constant body-frame drive and yaw, so the field acceleration is the turn's) within 1 mm; the
 * release point is the release geometry at that pose and the command within 1 mm.
 */
public class ReleasePredictionTest {
    @Test
    public void tauFromTheLoggedTiming() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.in.readToWriteS = 0.017;
        r.in.pwmFrameS = 0.02;
        r.loop();
        assertEquals(0.017 + r.p.cmdToReleaseS(ShotParams.POLLEN) + 0.01, r.solver.tauS, 1e-12);
        // no frame logged: the servo frame tunable
        r.in.pwmFrameS = 0.0;
        r.loop();
        assertEquals(0.017 + r.p.cmdToReleaseS(ShotParams.POLLEN) + 0.5 * r.p.servoFrameS, r.solver.tauS, 1e-12);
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
            double tau = r.solver.tauS;
            // the truth: integrate the body-frame drive with a fine step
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
            assertEquals(x, r.solver.relRobotX, 0.001);
            assertEquals(y, r.solver.relRobotY, 0.001);
            assertEquals(a, r.solver.relRobotTheta, 1e-9);
            // the release point at the predicted pose with the command
            ShotSolution s = r.sol;
            assertTrue(s.feasible);
            Vec3 p = new Vec3();
            ReleaseGeometry.pointInField(x, y, a, s.turretRad - s.nudgePsi, s.hoodRad, r.in.liftM,
                    ShotParams.POLLEN, p);
            double e = Math.sqrt(sq(p.x - s.releaseX) + sq(p.y - s.releaseY) + sq(p.z - s.releaseZ));
            assertTrue("release point off by " + e, e < 0.001);
        }
    }

    private static double sq(double v) {
        return v * v;
    }
}
