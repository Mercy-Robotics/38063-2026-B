package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

/**
 * Operation caps of one solve-and-check (SHOT-PHYSICS.md 9.9, 14; M4-PLAN.md 1.1): at most 72 surface lookups (the
 * worst case is 63: a cold UNKNOWN head, 3 cold passes of 16 + 2 plus one warm pass of the second piece), 500 RK4 steps,
 * 2000 derivative calls, 120 transcendental calls outside the integrals plus 96 per integral, and 2 integrals; over warm
 * and cold moving shots, the UNKNOWN head cold and warm, the lift-advice loop, camera aim, and the cross-check.
 */
public class ShotOpCountTest {
    static final int MAX_LOOKUPS = 72;
    static final int WORST_LOOKUPS = 63;
    static final int MAX_RK4 = 500;
    static final int MAX_DERIV = 2000;
    static final int MAX_TRANS = 120;
    static final int MAX_TRANS_PER_INTEGRAL = 96;
    static final int MAX_INTEGRALS = 2;

    private int maxLookups;
    private boolean sawAdvice;
    private boolean sawUnknownCold;
    private boolean sawCold;

    private void check(MovingShotSolverTest.Rig r, String what) {
        MovingShotSolver s = r.solver;
        String at = what + " loop t=" + r.t;
        assertTrue(at + " lookups " + s.lastLookups, s.lastLookups <= MAX_LOOKUPS);
        assertTrue(at + " lookups over the worst case " + s.lastLookups, s.lastLookups <= WORST_LOOKUPS);
        assertTrue(at + " rk4 " + s.lastRk4Steps, s.lastRk4Steps <= MAX_RK4);
        assertTrue(at + " deriv " + s.lastDerivCalls, s.lastDerivCalls <= MAX_DERIV);
        assertEquals(at + " four derivative calls a step", 4L * s.lastRk4Steps, s.lastDerivCalls);
        assertTrue(at + " transcendental " + s.lastTranscendental, s.lastTranscendental <= MAX_TRANS);
        assertTrue(at + " integrals " + s.lastIntegrals, s.lastIntegrals <= MAX_INTEGRALS);
        assertTrue(at + " integral transcendental " + s.lastIntegralTranscendental,
                s.lastIntegralTranscendental <= MAX_TRANS_PER_INTEGRAL * Math.max(1, s.lastIntegrals));
        assertEquals(s.lastLookups, r.sol.lookups);
        assertEquals(s.lastRk4Steps, r.sol.rk4Steps);
        maxLookups = Math.max(maxLookups, s.lastLookups);
        sawAdvice |= s.liftAdviceRan;
        sawCold |= s.lastCold && !s.lastUnknown;
        sawUnknownCold |= s.lastCold && s.lastUnknown;
    }

    private void run(MovingShotSolverTest.Rig r, int loops, String what) {
        for (int i = 0; i < loops; i++) {
            r.loop();
            check(r, what);
            r.settle();
        }
    }

    @Test
    public void everyScenarioStaysUnderTheCaps() {
        // warm and cold moving shots at short and long range, lift advice every 8th loop
        for (double range : new double[]{1.2, 2.5, 3.8}) {
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(range, 0.3, 0.8).moving(0.4, -0.2, 0.9);
            run(r, 24, "moving R " + range);
        }
        // the UNKNOWN head: cold, then warm
        MovingShotSolverTest.Rig u = new MovingShotSolverTest.Rig().at(2.0, -0.2, 0.0).moving(0.3, 0.1, -0.5);
        u.healthy(BallType.UNKNOWN);
        u.moving(0.3, 0.1, -0.5);
        run(u, 16, "unknown");
        // a pose jump forces a cold start each time
        MovingShotSolverTest.Rig j = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        for (int i = 0; i < 6; i++) {
            j.in.xM += (i % 2 == 0 ? 0.3 : -0.3);
            j.loop();
            check(j, "jump");
            j.settle();
        }
        // camera aim (pose untrusted, tags fresh) and the cross-check (pose trusted, tags fresh)
        for (boolean trusted : new boolean[]{false, true}) {
            MovingShotSolverTest.Rig c = new MovingShotSolverTest.Rig().at(2.2, 0.1, 0.5).moving(0.2, 0.2, 0.3);
            for (int i = 0; i < 12; i++) {
                c.in.tNowS = c.t;
                CameraRelativeAimTest.seeTags(c.cam, c.hive, c.in, 0.03);
                c.in.poseTrusted = trusted;
                c.loop();
                check(c, trusted ? "cross-check" : "camera aim");
                c.settle();
            }
        }
        assertTrue(sawAdvice);
        assertTrue(sawCold);
        assertTrue(sawUnknownCold);
        assertTrue("worst lookups seen " + maxLookups, maxLookups >= 2 * 18);
    }

    @Test
    public void unknownColdIsTheLookupWorstCase() {
        MovingShotSolverTest.Rig u = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        u.healthy(BallType.UNKNOWN);
        u.p.releaseTolM = 0.0; // never converges: all 3 cold passes run
        u.loop();
        assertTrue(u.solver.lastCold && u.solver.lastUnknown);
        assertEquals(3 * (u.p.coldCount + 2) + 7 + 2, u.solver.lastLookups);
        assertEquals(WORST_LOOKUPS, u.solver.lastLookups);
    }

    @Test
    public void liftAdviceLoopCost() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0).moving(0.3, 0.0, 0.0);
        int adviceLookups = -1;
        for (int i = 0; i < 16; i++) {
            r.loop();
            if (r.solver.liftAdviceRan) {
                adviceLookups = r.solver.lastLookups;
                check(r, "advice");
            }
            r.settle();
        }
        assertTrue(adviceLookups > 0);
        assertTrue(adviceLookups <= 3 * 9 + 9);
    }
}
