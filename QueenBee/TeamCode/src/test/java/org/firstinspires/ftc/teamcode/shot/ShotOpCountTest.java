package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

/** Work caps of one solve and check, so its time on the hub stays bounded. */
public class ShotOpCountTest {
    /** A cold UNKNOWN piece: 3 passes of 16 + 2 lookups, then one warm pass of 7 + 2 for the second type. */
    private static final int WORST_LOOKUPS = 63;
    private static final int MAX_RK4_STEPS = 500;

    private boolean sawAdvice;
    private boolean sawUnknownCold;
    private boolean sawCold;

    private void loop(MovingShotSolverTest.Rig r, String what) {
        r.loop();
        String at = what + " loop t=" + r.t;
        assertTrue(at + " lookups " + r.sol.lookups, r.sol.lookups <= WORST_LOOKUPS);
        assertTrue(at + " rk4 " + r.sol.rk4Steps, r.sol.rk4Steps <= MAX_RK4_STEPS);
        sawAdvice |= r.solver.liftAdviceRan;
        sawCold |= r.solver.lastCold && !r.solver.lastUnknown;
        sawUnknownCold |= r.solver.lastCold && r.solver.lastUnknown;
        r.settle();
    }

    @Test
    public void everyScenarioStaysUnderTheCaps() {
        for (double range : new double[]{1.2, 2.5, 3.8}) {
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(range, 0.3, 0.8).moving(0.4, -0.2, 0.9);
            for (int i = 0; i < 24; i++) {
                loop(r, "moving R " + range);
            }
        }
        MovingShotSolverTest.Rig u = new MovingShotSolverTest.Rig().at(2.0, -0.2, 0.0).moving(0.3, 0.1, -0.5);
        u.healthy(BallType.UNKNOWN);
        for (int i = 0; i < 16; i++) {
            loop(u, "unknown");
        }
        // a pose jump forces a cold start each time
        MovingShotSolverTest.Rig j = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        for (int i = 0; i < 6; i++) {
            j.in.xM += (i % 2 == 0 ? 0.3 : -0.3);
            loop(j, "jump");
        }
        // camera aim (pose untrusted), then the cross-check (pose trusted)
        for (boolean trusted : new boolean[]{false, true}) {
            MovingShotSolverTest.Rig c = new MovingShotSolverTest.Rig().at(2.2, 0.1, 0.5).moving(0.2, 0.2, 0.3);
            for (int i = 0; i < 12; i++) {
                c.in.tNowS = c.t;
                CameraRelativeAimTest.seeTags(c.hive, c.in, 0.03);
                c.in.poseTrusted = trusted;
                loop(c, trusted ? "cross-check" : "camera aim");
            }
        }
        assertTrue(sawAdvice);
        assertTrue(sawCold);
        assertTrue(sawUnknownCold);
    }

    @Test
    public void unknownColdIsTheLookupWorstCase() {
        MovingShotSolverTest.Rig u = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        u.healthy(BallType.UNKNOWN);
        u.p.releaseTolM = 0.0; // never converges: all 3 cold passes run
        loop(u, "unknown cold");
        assertTrue(sawUnknownCold);
        assertEquals(WORST_LOOKUPS, u.sol.lookups);
    }
}
