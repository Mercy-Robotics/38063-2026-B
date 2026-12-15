package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * The turret feedforward (SHOT-PHYSICS.md 9.3 step 5, S7; M4-PLAN.md 1.1): the commanded turret rate is the turret
 * point's line-of-sight rate to the aim minus the chassis yaw rate, within 1% of a numeric derivative of the turret
 * point's bearing at release.
 */
public class TurretRateFeedforwardTest {
    /** The bearing from the turret point to (cx, cy) with the robot at (x, y, th). */
    private static double bearing(double x, double y, double th, double cx, double cy) {
        double tx = x + Math.cos(th) * QbConfig.Turret.AXIS_X_M - Math.sin(th) * QbConfig.Turret.AXIS_Y_M;
        double ty = y + Math.sin(th) * QbConfig.Turret.AXIS_X_M + Math.cos(th) * QbConfig.Turret.AXIS_Y_M;
        return Math.atan2(cy - ty, cx - tx);
    }

    @Test
    public void withinOnePercentOfTheNumericDerivative() {
        double[][] cases = {
            // vx, vy, omega, heading
            {0.5, 0.0, 0.0, 0.2},
            {0.0, -0.4, 0.0, 1.0},
            {0.3, 0.2, 1.2, -0.5},
            {-0.2, 0.4, -0.8, 2.2},
            {0.0, 0.0, 1.5, 0.0},
        };
        int checked = 0;
        for (double[] c : cases) {
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.3, c[3]).moving(c[0], c[1], c[2]);
            r.p.velTauS = 0.0; // constant velocity: the release velocity is the velocity now
            ShotSolution s = r.settleLoops(2);
            assertTrue(s.feasible);
            double cx = r.in.target.aim.x;
            double cy = r.in.target.aim.y;
            double x = r.solver.relRobotX;
            double y = r.solver.relRobotY;
            double th = r.solver.relRobotTheta;
            double h = 1e-4;
            double b1 = bearing(x + c[0] * h, y + c[1] * h, th + c[2] * h, cx, cy);
            double b0 = bearing(x - c[0] * h, y - c[1] * h, th - c[2] * h, cx, cy);
            double numeric = (b1 - b0) / (2 * h) - c[2];
            double scale = Math.max(Math.abs(numeric), 0.05);
            assertEquals("case " + checked, numeric, s.turretRateRadPerS, 0.01 * scale);
            checked++;
        }
        assertEquals(5, checked);
    }
}
