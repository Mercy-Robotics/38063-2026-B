package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class S2HealthTest {
    @Test
    public void twoS1PassesWithoutAnEdgeFault() {
        S2Health h = new S2Health();
        h.update(0.0, true, false, false, true, false, false);
        h.update(h.passToEdgeS, false, false, false, true, false, false);
        assertFalse("one miss is not a fault", h.faulted());
        h.update(2.0, true, false, false, true, false, false);
        h.update(2.0 + h.passToEdgeS, false, false, false, true, false, false);
        assertTrue(h.faulted());
        assertTrue(h.raisedThisLoop());
        assertEquals(S2Health.Why.STUCK_CLEAR, h.why());
        assertEquals(3, h.cap(4));
    }

    @Test
    public void anEdgeClearsTheMisses() {
        S2Health h = new S2Health();
        h.update(0.0, true, false, false, true, false, false);
        h.update(h.passToEdgeS, false, false, false, true, false, false);
        h.update(2.0, false, true, false, true, false, false);
        h.update(3.0, true, false, false, true, false, false);
        h.update(3.0 + h.passToEdgeS, false, false, false, true, false, false);
        assertFalse(h.faulted());
    }

    @Test
    public void theWaitOnlyRunsWhileTheIndexerRuns() {
        S2Health h = new S2Health();
        for (int k = 0; k < 4; k++) {
            double t = 2.0 * k;
            h.update(t, true, false, false, true, false, false);
            h.update(t + 0.1, false, false, false, false, false, false);
            h.update(t + h.passToEdgeS + 0.1, false, false, false, false, false, false);
        }
        assertFalse(h.faulted());
    }

    @Test
    public void blockedAcrossAGateTurnFaults() {
        S2Health h = new S2Health();
        h.update(0.0, false, false, true, true, true, false);
        h.update(h.stuckBlockedS - 0.01, false, false, true, true, false, false);
        assertFalse(h.faulted());
        h.update(h.stuckBlockedS, false, false, true, true, false, false);
        assertTrue(h.faulted());
        assertEquals(S2Health.Why.STUCK_BLOCKED, h.why());
    }

    @Test
    public void aBallStagedLongThenFedCleanlyIsNotAFault() {
        S2Health h = new S2Health();
        for (double t = 0.0; t < 10.0; t += 0.5) {
            h.update(t, false, false, true, false, false, false);   // staged, waiting for its shot
        }
        h.update(10.0, false, false, true, true, true, false);      // the feed turn starts
        h.update(10.3, false, false, false, true, true, false);     // the ball leaves the beam
        assertFalse("the blocked time runs from the turn, not from the staging", h.faulted());
    }

    @Test
    public void theNextBallArrivingDuringATurnAndWaitingIsNotAFault() {
        S2Health h = new S2Health();
        h.update(0.0, false, false, true, true, true, false);   // the feed turn starts on the staged ball
        h.update(0.2, false, false, false, true, true, false);  // it leaves
        h.update(0.4, false, true, true, true, true, false);    // the next one arrives before the turn ends
        for (double t = 0.5; t < 20.0; t += 0.5) {
            h.update(t, false, false, true, false, false, false);
        }
        assertFalse(h.faulted());
    }

    @Test
    public void aBallStagedLongThatStaysThroughATurnFaults() {
        S2Health h = new S2Health();
        for (double t = 0.0; t < 10.0; t += 0.5) {
            h.update(t, false, false, true, false, false, false);
        }
        h.update(10.0, false, false, true, true, true, false);
        h.update(10.0 + h.stuckBlockedS - 0.01, false, false, true, true, false, false);
        assertFalse(h.faulted());
        h.update(10.0 + h.stuckBlockedS, false, false, true, true, false, false);
        assertTrue(h.faulted());
        assertEquals(S2Health.Why.STUCK_BLOCKED, h.why());
    }

    @Test
    public void blockedWithNoGateTurnIsAStagedBallNotAFault() {
        S2Health h = new S2Health();
        for (double t = 0.0; t < 20.0; t += 0.5) {
            h.update(t, false, false, true, false, false, false);
        }
        assertFalse(h.faulted());
        assertEquals(4, h.cap(4));
    }

    @Test
    public void anEdgeClearsTheDips() {
        S2Health h = new S2Health();
        for (int i = 0; i < 20; i++) {
            h.update(i, false, false, false, true, false, true);
            h.update(i + 0.5, false, i % 3 == 2, false, true, false, false); // a healthy edge every third ball
        }
        assertFalse(h.faulted());
    }

    @Test
    public void dipsWithoutAnEdgeFaultAndInitClears() {
        S2Health h = new S2Health();
        for (int i = 0; i < h.dipFaultCount; i++) {
            assertFalse("a ball with a hole on the beam, " + i + " times", h.faulted());
            h.update(0.0, false, false, false, true, false, true);
        }
        assertTrue(h.faulted());
        assertEquals(S2Health.Why.DIP_WITHOUT_EDGE, h.why());
        h.update(1.0, false, false, false, true, false, false);
        assertFalse("raised once", h.raisedThisLoop());
        assertTrue("latched until INIT", h.faulted());
        h.resetForInit();
        assertFalse(h.faulted());
        assertEquals(S2Health.Why.NONE, h.why());
        assertEquals(2, h.cap(2));
    }
}
