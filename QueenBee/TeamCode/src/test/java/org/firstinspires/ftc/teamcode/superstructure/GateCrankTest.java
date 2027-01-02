package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class GateCrankTest {
    private static final double DT = 0.01;

    /** Runs until {@code tEnd}; an S2 edge at {@code edgeAt} (NaN = none). Returns the time reached. */
    private static double run(GateCrank g, double t0, double tEnd, double edgeAt, boolean staged) {
        double t = t0;
        while (t < tEnd - 1e-9) {
            t += DT;
            boolean edge = !Double.isNaN(edgeAt) && Math.abs(t - edgeAt) < DT / 2.0;
            g.update(t, DT, edge, staged);
        }
        return t;
    }

    @Test
    public void aNormalFeedIsOneTurnAndTheEdgeSetsThePhase() {
        GateCrank g = new GateCrank();
        assertTrue(g.closed());
        assertTrue(g.feed(0.0, false));
        assertEquals(GateCrank.Event.FEED_STARTED, g.event());
        assertFalse("one feed at a time", g.feed(0.0, false));
        double turnS = 1.0 / g.rateTurnsPerS;
        run(g, 0.0, turnS * g.releasePhase, turnS * g.releasePhase, false);
        assertEquals(g.feedPower, g.power(), 0.0);
        run(g, turnS * g.releasePhase, turnS + 0.05, Double.NaN, false);
        assertTrue(g.closed());
        assertTrue(g.takeTurnDone());
        assertFalse(g.takeTurnDone());
        assertFalse(g.suspect());
        assertEquals(0.0, g.power(), 0.0);
    }

    @Test
    public void theFirstFeedAfterARestartUsesTheLongerTimeout() {
        GateCrank g = new GateCrank();
        assertFalse(g.phaseKnown());
        g.feed(0.0, false);
        assertEquals(g.nominalPollenS * g.firstTimeoutFactor, g.timeoutS(), 1e-9);
        run(g, 0.0, 0.1, 0.1, false);
        assertTrue("the first S2 edge sets the phase", g.phaseKnown());
        run(g, 0.1, 1.0, Double.NaN, false);
        g.feed(1.0, true);
        assertEquals(g.nominalNectarS * g.timeoutFactor, g.timeoutS(), 1e-9);
    }

    @Test
    public void noEdgeFinishesSlowlyAndAClearGateEndsTheTurnAsSuspect() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        double t = run(g, 0.0, g.timeoutS(), Double.NaN, false);
        assertEquals(GateCrank.State.FINISH_SLOW, g.state());
        assertTrue(g.suspect());
        assertEquals(g.slowPower, g.power(), 0.0);
        run(g, t, t + 5.0, Double.NaN, false);
        assertTrue(g.closed());
        assertTrue("the suspect mark stays for the shot", g.suspect());
    }

    @Test
    public void anUnseenBallTakesOneTurnOnceThePhaseIsKnown() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        run(g, 0.0, 1.0, 0.1, false);
        g.feed(1.0, true);
        run(g, 1.0, 1.0 + 1.0 / g.rateTurnsPerS + 2.0 * DT, Double.NaN, false);
        assertTrue(g.closed());
        g.feed(2.0, true);
        run(g, 2.0, 2.0 + 1.0 / g.rateTurnsPerS + 2.0 * DT, Double.NaN, true);
        assertFalse("a ball still on S2 is stuck", g.closed());
    }

    @Test
    public void aStuckBallReversesAndRetriesOnceThenFaults() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        boolean sawReverse = false;
        boolean sawRetry = false;
        double t = 0.0;
        while (t < 20.0 && !g.faulted()) {
            t += DT;
            g.update(t, DT, false, true);
            if (g.state() == GateCrank.State.REVERSE) {
                sawReverse = true;
                assertEquals(g.reversePower, g.indexerOverride(), 0.0);
                assertEquals(0.0, g.power(), 0.0);
            }
            sawRetry |= g.state() == GateCrank.State.RETRY;
        }
        assertTrue(sawReverse);
        assertTrue(sawRetry);
        assertTrue("GATE_FAULT after the one retry", g.faulted());
        assertEquals(GateCrank.Event.GATE_FAULT, g.event());
        assertFalse("no feeding after a fault", g.feed(t, false));
        g.halt();
        assertTrue("halt keeps the fault", g.faulted());
    }

    @Test
    public void theRetrysEdgeCompletesTheTurn() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        double t = 0.0;
        while (g.state() != GateCrank.State.RETRY && t < 10.0) {
            t += DT;
            g.update(t, DT, false, true);
        }
        assertEquals(GateCrank.State.RETRY, g.state());
        t += DT;
        g.update(t, DT, true, true);
        assertEquals(GateCrank.Event.RELEASED, g.event());
        run(g, t, t + 2.0, Double.NaN, false);
        assertTrue(g.closed());
        assertFalse(g.faulted());
    }

    @Test
    public void everyStateEndsInBoundedTime() {
        GateCrank g = new GateCrank();
        g.feed(0.0, true);
        double t = 0.0;
        while (!g.closed() && !g.faulted()) {
            t += DT;
            g.update(t, DT, false, true);
            assertTrue("a wait that never ends", t < 10.0);
        }
    }

    @Test
    public void aBadDtNeverMovesThePhase() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        g.update(0.01, Double.NaN, false, false);
        g.update(0.02, -1.0, false, false);
        assertEquals(0.0, g.phase(), 0.0);
        g.update(0.03, 100.0, false, false);
        assertTrue("the phase estimate never runs away", g.phase() <= 1.0);
    }

    /**
     * The turns the crank is sent on after loop {@code edgeLoop}'s S2 edge, until it says CLOSED; {@code balls} edges,
     * three loops apart.
     */
    private static double travelAfterEdge(GateCrank g, int edgeLoop, int balls) {
        assertTrue(g.feed(0.0, false));
        double travel = 0.0;
        for (int k = 1; k < 500 && g.state() != GateCrank.State.IDLE || k == 1; k++) {
            boolean edge = k >= edgeLoop && (k - edgeLoop) % 3 == 0 && (k - edgeLoop) / 3 < balls;
            g.update(k * DT, DT, edge, false);
            if (k >= edgeLoop) {
                travel += g.rateTurnsPerS * g.power() / g.feedPower * DT;
            }
        }
        assertTrue(g.closed());
        return travel;
    }

    /** Only the first ball of a stream is at the release point: a later edge must not move the phase back. */
    @Test
    public void aStreamOfBallsInOneTurnStillEndsWithTheFingerClosed() {
        int edgeLoop = (int) Math.round(new GateCrank().releasePhase / new GateCrank().rateTurnsPerS / DT);
        for (int balls = 1; balls <= 4; balls++) {
            GateCrank g = new GateCrank();
            double turn = g.releasePhase + travelAfterEdge(g, edgeLoop, balls);
            assertEquals(balls + " balls", 1.0, turn, g.rateTurnsPerS * DT + 1e-9);
        }
    }

    @Test
    public void aHaltedTurnIsNotClosed() {
        GateCrank g = new GateCrank();
        assertTrue(g.feed(0.0, false));
        run(g, 0.0, 0.05, Double.NaN, true);
        assertEquals(GateCrank.State.TURNING, g.state());
        g.halt();
        assertEquals(0.0, g.power(), 0.0);
        assertFalse("a crank left half-turned is not closed", g.closed());
    }

    /** Before the release point the ball is still at the finger, whatever S2 shows: turning on would let it go. */
    @Test
    public void aTurnHaltedBeforeTheReleaseIsNotTurnedHome() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        run(g, 0.0, 1.0, 0.1, false); // the phase is known
        assertTrue(g.feed(1.0, false));
        run(g, 1.0, 1.06, Double.NaN, true);
        g.halt();
        assertTrue(g.phaseKnown() && g.phase() < g.releasePhase);
        assertFalse(g.close(1.1));
        assertEquals(GateCrank.State.IDLE, g.state());
    }

    /** AUTO may end in a turn: TeleOp knows where the finger was, and can turn it home. A fault carries no phase. */
    @Test
    public void theNextOpModeKnowsWhereATurnStopped() {
        GateCrank auto = new GateCrank();
        auto.feed(0.0, false);
        double edgeAt = auto.releasePhase / auto.rateTurnsPerS;
        auto.update(edgeAt, edgeAt, true, false);
        auto.halt();
        GateCrank teleOp = new GateCrank();
        teleOp.restore();
        assertFalse(teleOp.closed());
        assertTrue(teleOp.phaseKnown());
        assertEquals(auto.phase(), teleOp.phase(), 0.0);
        assertTrue(teleOp.close(0.0));
        teleOp.fault();
        GateCrank next = new GateCrank();
        next.restore();
        assertFalse(next.closed());
        assertFalse(next.phaseKnown());
        GateCrank.forgetLeftOpen();
    }

    /** A finger held at closed for an unread S2 does not travel, so the gap adds nothing to its phase. */
    @Test
    public void aFingerHeldForAnUnreadBeamDoesNotTravel() {
        for (double gapS : new double[] {0.2, 0.3, 0.45}) {
            GateCrank g = new GateCrank();
            g.feed(0.0, false);
            run(g, 0.0, 1.0, 0.1, false); // the phase is known
            assertTrue(g.feed(1.0, false));
            double dt = 0.01;
            double travel = 0.0;
            double t = 1.0;
            double unreadFrom = Double.NaN;
            for (int k = 0; k < 300 && (g.state() != GateCrank.State.IDLE || k == 0); k++) {
                t += dt;
                travel += g.power() / g.feedPower * g.rateTurnsPerS * dt; // last loop's command moved the finger
                if (Double.isNaN(unreadFrom) && g.state() == GateCrank.State.FINISH_SLOW) {
                    unreadFrom = t;
                }
                boolean unread = t - unreadFrom < gapS;
                g.unread(unread);
                g.update(t, dt, false, true);
            }
            assertEquals(GateCrank.State.IDLE, g.state());
            assertEquals("gap " + gapS + ": the finger is where the code says", travel - 1.0, g.phase(), 0.05);
        }
        GateCrank.forgetLeftOpen();
    }

    /** A slow loop with the S2 edge in it: the edge may have come at its start, so the finger is not at the release. */
    @Test
    public void aSlowLoopWithTheEdgeDoesNotReadAsClosedWhenTheFingerIsPast() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        run(g, 0.0, 1.0, 0.1, false); // the phase is known
        assertTrue(g.feed(1.0, false));
        double t = 1.0;
        double travel = 0.0;
        for (int k = 0; k < 100 && g.state() != GateCrank.State.IDLE || k == 0; k++) {
            double dt = k == 0 ? 0.16 : k == 1 ? 0.11 : 0.005;
            t += dt;
            travel += (k == 0 ? 1.0 : g.power() / g.feedPower) * g.rateTurnsPerS * dt;
            g.update(t, dt, k == 1, k == 0); // the edge came at the start of the second loop
        }
        assertEquals(GateCrank.State.IDLE, g.state());
        assertTrue("finger at " + travel, !g.closed() || Math.abs(travel - 1.0) <= g.closedTurns);
        GateCrank.forgetLeftOpen();
    }

    /** A dip whose first low sample came in a slow loop says little of the finger's place. */
    @Test
    public void aDipSeenInASlowLoopDoesNotReadAsClosed() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        run(g, 0.0, 1.0, 0.1, false); // the phase is known
        assertTrue(g.feed(1.0, false));
        double t = 1.0;
        while (g.phase() < 0.7) {
            t += 0.005;
            g.update(t, 0.005, false, true);
        }
        for (int k = 0; k < 200 && (g.state() != GateCrank.State.IDLE || k == 0); k++) {
            t += 0.005;
            g.evidence(k == 0, false, false);
            g.seen(Double.NaN, Double.NaN, k == 0 ? 0.11 : Double.NaN);
            g.update(t, 0.005, false, false);
        }
        assertEquals(GateCrank.State.IDLE, g.state());
        assertTrue(!g.closed());
        GateCrank.forgetLeftOpen();
    }

    /** The doubt of a slow loop's edge goes with the phase into the next OpMode. */
    @Test
    public void aSlowLoopsEdgeStaysInDoubtInTheNextOpMode() {
        GateCrank first = new GateCrank();
        first.feed(0.0, false);
        first.update(0.11, 0.11, true, false);
        first.halt();
        GateCrank next = new GateCrank();
        next.restore();
        assertTrue(next.feed(1.0, false));
        run(next, 1.0, 2.0, Double.NaN, false);
        assertEquals(GateCrank.State.IDLE, next.state());
        assertFalse(next.closed());
        GateCrank.forgetLeftOpen();
    }

    @Test
    public void haltStopsTheFeed() {
        GateCrank g = new GateCrank();
        g.feed(0.0, false);
        g.halt();
        assertTrue(g.closed());
        assertEquals(0.0, g.power(), 0.0);
        assertTrue(Double.isNaN(g.indexerOverride()));
    }
}
