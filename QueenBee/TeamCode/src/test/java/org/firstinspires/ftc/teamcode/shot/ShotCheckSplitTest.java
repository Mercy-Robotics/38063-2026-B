package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The check split (SHOT-PHYSICS.md 9.6; M4-PLAN.md 1.1): run A flies the command (the model's own error, which the
 * nudge absorbs) and run B flies the measured mechanisms (P(make) and the gate, never the nudge). A steady 0.5 deg turret
 * lag leaves the nudge under 0.05 deg after 200 loops; a wheel 6% low leaves the command unchanged; an Sspin0 mismatch
 * (the check's spin against the surface's) is nudged out within 20 loops with under 10% overshoot. On a still robot
 * (where run B may stand in for run A) a low wheel or a turret off its command never moves the nudge either (M4 review:
 * only a settled robot, every mechanism on its command, skips run A).
 */
public class ShotCheckSplitTest {
    private static final double DEG = Math.PI / 180.0;

    private static MovingShotSolverTest.Rig moving(ShotParams p) {
        return new MovingShotSolverTest.Rig(p, false).at(2.2, 0.15, 0.4).moving(0.3, -0.15, 0.2);
    }

    private static MovingShotSolverTest.Rig still(ShotParams p) {
        return new MovingShotSolverTest.Rig(p, false).at(2.0, 0.0, 0.3);
    }

    @Test
    public void stillRobotLowWheelLeavesTheNudgeAlone() {
        ShotParams p = ShotFixtures.freshParams();
        MovingShotSolverTest.Rig ok = still(p);
        MovingShotSolverTest.Rig low = still(ShotFixtures.freshParams());
        for (int i = 0; i < 100; i++) {
            ok.loop();
            ok.settle();
            low.loop();
            low.settle();
            low.in.wheelRadPerS *= 0.94; // the wheel dips after each ball and recovers
            low.in.wheelAtReleaseRadPerS *= 0.94;
        }
        ok.loop();
        low.loop();
        assertTrue(ok.solver.leadDeadZone && ok.sol.feasible && low.sol.feasible);
        double nOk = ok.solver.nudgeV(MovingShotSolver.SLOT_POLLEN);
        double nLow = low.solver.nudgeV(MovingShotSolver.SLOT_POLLEN);
        // before the fix run B (6% short) drove the nudge to its +1.5% clamp in 100 loops
        assertTrue("nudge " + nLow, Math.abs(nLow) < 0.25 * p.nudgeMaxVRel);
        assertEquals(nOk, nLow, 0.002);
        assertEquals(ok.sol.wheelRadPerS, low.sol.wheelRadPerS, 0.003 * ok.sol.wheelRadPerS);
        assertTrue(low.sol.missM > ok.sol.missM + 0.01); // run B still sees the short ball
    }

    @Test
    public void stillRobotTurretOffItsCommandIsNotNudged() {
        MovingShotSolverTest.Rig r = still(ShotFixtures.freshParams());
        for (int i = 0; i < 200; i++) {
            r.loop();
            r.settle();
            r.in.turretRad -= 0.5 * DEG; // stopped, but half a degree off its command
        }
        r.loop();
        assertTrue(r.solver.leadDeadZone && r.sol.feasible);
        assertTrue("nudgePsi " + r.solver.nudgePsi(MovingShotSolver.SLOT_POLLEN) / DEG,
                Math.abs(r.solver.nudgePsi(MovingShotSolver.SLOT_POLLEN)) < 0.05 * DEG);
        assertTrue(Math.abs(r.sol.biasLatM) > 0.005);
    }

    @Test
    public void steadyTurretLagIsNotNudged() {
        MovingShotSolverTest.Rig r = moving(ShotFixtures.freshParams());
        for (int i = 0; i < 200; i++) {
            r.loop();
            r.settle();
            r.in.turretRad -= 0.5 * DEG; // the turret lags the command at release
        }
        r.loop();
        assertTrue(r.sol.feasible);
        assertTrue("nudgePsi " + r.solver.nudgePsi(MovingShotSolver.SLOT_POLLEN) / DEG,
                Math.abs(r.solver.nudgePsi(MovingShotSolver.SLOT_POLLEN)) < 0.05 * DEG);
        // run B sees it: the measured crossing is off to the side
        assertTrue(Math.abs(r.sol.biasLatM) > 0.005);
    }

    @Test
    public void lowWheelLeavesTheCommandUnchanged() {
        MovingShotSolverTest.Rig ok = moving(ShotFixtures.freshParams());
        MovingShotSolverTest.Rig low = moving(ShotFixtures.freshParams());
        for (int i = 0; i < 100; i++) {
            ok.loop();
            ok.settle();
            low.loop();
            low.settle();
            low.in.wheelRadPerS *= 0.94;
            low.in.wheelAtReleaseRadPerS *= 0.94;
        }
        ok.loop();
        low.loop();
        assertEquals(ok.sol.wheelRadPerS, low.sol.wheelRadPerS, 0.0);
        assertEquals(ok.sol.hoodRad, low.sol.hoodRad, 0.0);
        assertEquals(ok.sol.turretRad, low.sol.turretRad, 0.0);
        assertEquals(ok.solver.nudgeV(MovingShotSolver.SLOT_POLLEN),
                low.solver.nudgeV(MovingShotSolver.SLOT_POLLEN), 0.0);
        // run B sees the short ball
        assertTrue(low.sol.missM > ok.sol.missM + 0.01);
    }

    @Test
    public void spinMismatchConvergesWithoutOvershoot() {
        // a surface with Magnus lift on (CL scale 1) at the nominal Sspin0; the check then spins the ball 40% faster
        BallSpec lifting = ShotFixtures.pollen().withAero(ShotFixtures.pollen().cd, 1.0);
        ShotSurface surf = ShotSurfaceBuilder.build(ShotParams.POLLEN, lifting, ShotFixtures.air(),
                ShotFixtures.spinRatio(ShotParams.POLLEN), ShotFixtures.coarseGrid(), ShotFixtures.BUILD_STEP_S);
        ShotParams p = ShotFixtures.freshParams();
        p.spinEtaPollen *= 1.4;
        MovingShotSolverTest.Rig r = moving(p);
        r.solver.swapSurface(MovingShotSolver.SLOT_POLLEN, surf);
        r.loop(); // the swap lands at this loop boundary (a cold start)
        r.settle();
        int n = 120;
        double[] nv = new double[n];
        double[] np = new double[n];
        for (int i = 0; i < n; i++) {
            r.loop();
            r.settle();
            nv[i] = r.solver.nudgeV(MovingShotSolver.SLOT_POLLEN);
            np[i] = r.solver.nudgePsi(MovingShotSolver.SLOT_POLLEN);
        }
        double fv = nv[n - 1];
        double fp = np[n - 1];
        assertTrue("a mismatch to nudge out: " + fv, Math.abs(fv) > 1e-4);
        assertTrue(Math.abs(fv) < p.nudgeMaxVRel);
        // within 10% of the final value by loop 20, and never more than 10% past it
        assertEquals(fv, nv[19], 0.1 * Math.abs(fv));
        for (int i = 0; i < n; i++) {
            assertTrue("overshoot at " + i + ": " + nv[i] + " vs " + fv, Math.abs(nv[i]) <= 1.1 * Math.abs(fv));
            assertTrue(Math.signum(nv[i]) == Math.signum(fv) || nv[i] == 0.0);
        }
        if (Math.abs(fp) > 0.01 * DEG) {
            assertEquals(fp, np[19], 0.1 * Math.abs(fp));
        }
        // run A (the command without the nudge) still shows the mismatch; run B (the mechanisms at the nudged command)
        // crosses nearer the aim (the rest is the coarse surface's sensitivity estimate)
        assertTrue("run A bias " + r.sol.biasVertA, Math.abs(r.sol.biasVertA) > 0.005);
        assertTrue("run B bias " + r.sol.biasVertM, Math.abs(r.sol.biasVertM) < 0.6 * Math.abs(r.sol.biasVertA));
    }
}
