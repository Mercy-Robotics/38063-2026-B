package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class S2HealthTest {
    @Test
    public void twoS1PassesWithoutAnEdgeFault() {
        S2Health h = new S2Health();
        h.update(0.0, true, false, false, true, false);
        h.update(h.passToEdgeS, false, false, false, true, false);
        assertFalse("one miss is not a fault", h.faulted());
        h.update(2.0, true, false, false, true, false);
        h.update(2.0 + h.passToEdgeS, false, false, false, true, false);
        assertTrue(h.faulted());
        assertTrue(h.raisedThisLoop());
        assertEquals(S2Health.Why.STUCK_CLEAR, h.why());
        assertEquals(3, h.cap(4));
    }

    @Test
    public void anEdgeClearsTheMisses() {
        S2Health h = new S2Health();
        h.update(0.0, true, false, false, true, false);
        h.update(h.passToEdgeS, false, false, false, true, false);
        h.update(2.0, false, true, false, true, false);
        h.update(3.0, true, false, false, true, false);
        h.update(3.0 + h.passToEdgeS, false, false, false, true, false);
        assertFalse(h.faulted());
    }

    @Test
    public void theWaitOnlyRunsWhileTheIndexerRuns() {
        S2Health h = new S2Health();
        for (int k = 0; k < 4; k++) {
            double t = 2.0 * k;
            h.update(t, true, false, false, true, false);
            h.update(t + 0.1, false, false, false, false, false);
            h.update(t + h.passToEdgeS + 0.1, false, false, false, false, false);
        }
        assertFalse(h.faulted());
    }

    @Test
    public void blockedAfterTheGateGaveUpFaults() {
        S2Health h = new S2Health();
        h.update(0.0, false, false, true, true, true);
        h.update(h.stuckBlockedS - 0.01, false, false, true, true, true);
        assertFalse(h.faulted());
        h.update(h.stuckBlockedS, false, false, true, true, true);
        assertTrue(h.faulted());
        assertEquals(S2Health.Why.STUCK_BLOCKED, h.why());
    }

    /**
     * The real crank with {@code balls} touching balls, so no loop sees a gap between them: each turn or retry passes one
     * at the release phase and S2 reads clear only once the last has left. {@code balls} below 0 is a stuck beam. A turn
     * halted at {@code haltS} is not fed again.
     */
    private static S2Health crank(double dt, int balls, double haltS) {
        GateCrank gate = new GateCrank();
        S2Health h = new S2Health();
        boolean blocked = true;
        boolean passed = false;
        boolean halted = false;
        double last = 0.0;
        for (double t = 0.0; t < 20.0; t += dt) {
            if (balls != 0 && !halted) {
                gate.feed(t, false);
            }
            if (!halted && t >= haltS) {
                gate.halt();
                halted = true;
            }
            boolean edge = false;
            if (gate.phase() < last) {
                passed = false;
            }
            last = gate.phase();
            if (balls > 0 && !passed && last >= gate.releasePhase) {
                passed = true;
                if (--balls == 0) {
                    blocked = false;
                    edge = true;
                }
            }
            gate.update(t, dt, edge, blocked);
            h.update(t, false, false, blocked, true, gate.faulted());
        }
        return h;
    }

    private static final double[] LOOPS = {0.015, 0.02, 0.025};

    @Test
    public void aTouchingPairWhoseGapNoLoopSeesIsNotAFault() {
        for (double dt : LOOPS) {
            assertFalse("loop " + dt, crank(dt, 2, Double.POSITIVE_INFINITY).faulted());
        }
    }

    /** HOLD FIRE just after the turn starts: the staged ball stays on S2 for as long as the driver holds. */
    @Test
    public void aHaltedTurnThatLeavesItsBallOnTheBeamIsNotAFault() {
        for (double dt : LOOPS) {
            assertFalse("loop " + dt, crank(dt, 1, 0.05).faulted());
        }
    }

    @Test
    public void aStuckBeamFaults() {
        for (double dt : LOOPS) {
            assertEquals("loop " + dt, S2Health.Why.STUCK_BLOCKED, crank(dt, -1, Double.POSITIVE_INFINITY).why());
        }
    }

    @Test
    public void aLostReadingStartsTheWaitsOver() {
        S2Health h = new S2Health();
        h.update(0.0, false, false, true, true, true);
        h.unread();
        h.update(h.stuckBlockedS, false, false, true, true, true);
        assertFalse(h.faulted());
    }

    @Test
    public void aBallStagedLongThenFedCleanlyIsNotAFault() {
        S2Health h = new S2Health();
        for (double t = 0.0; t < 10.0; t += 0.5) {
            h.update(t, false, false, true, false, false);   // staged, waiting for its shot
        }
        h.update(10.0, false, false, true, true, false);     // the feed turn starts
        h.update(10.3, false, false, false, true, false);    // the ball leaves the beam
        assertFalse(h.faulted());
    }

    @Test
    public void blockedWithNoGateTurnIsAStagedBallNotAFault() {
        S2Health h = new S2Health();
        for (double t = 0.0; t < 20.0; t += 0.5) {
            h.update(t, false, false, true, false, false);
        }
        assertFalse(h.faulted());
        assertEquals(4, h.cap(4));
    }

    @Test
    public void anEdgeClearsTheDips() {
        S2Health h = new S2Health();
        for (int i = 0; i < 20; i++) {
            h.update(i, false, false, false, true, false);
            h.dipWithoutEdge();
            h.update(i + 0.5, false, i % 3 == 2, false, true, false); // a healthy edge every third ball
        }
        assertFalse(h.faulted());
    }

    @Test
    public void dipsWithoutAnEdgeFaultAndInitClears() {
        S2Health h = new S2Health();
        for (int i = 0; i < h.dipFaultCount; i++) {
            assertFalse("a ball with a hole on the beam, " + i + " times", h.faulted());
            h.dipWithoutEdge();
        }
        assertTrue(h.faulted());
        assertEquals(S2Health.Why.DIP_WITHOUT_EDGE, h.why());
        h.update(1.0, false, false, false, true, false);
        assertFalse("raised once", h.raisedThisLoop());
        assertTrue("latched until INIT", h.faulted());
        h.resetForInit();
        assertFalse(h.faulted());
        assertEquals(S2Health.Why.NONE, h.why());
        assertEquals(2, h.cap(2));
    }
}
