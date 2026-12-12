package org.firstinspires.ftc.teamcode.queenbee.logic.indexer;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Indexer;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.junit.Test;

/**
 * IndexerLogic with its BallCounter: the jam rule, unjam cycles, misfeed retry, the gate window (normal and late), firing
 * while intaking, and the purge check (sensors.md "Shot" and "Re-anchor rules").
 */
public class IndexerLogicTest {
    private static final double DT = 0.01;
    private static final BallType P = BallType.POLLEN;
    private static final IndexerLogic.IntakeRequest NONE = IndexerLogic.IntakeRequest.NONE;

    private final BallCounter counter = new BallCounter();
    private final IndexerLogic idx = new IndexerLogic(counter);
    private double t;

    private void step(boolean s2, boolean s2Fell, boolean dip) {
        t += DT;
        idx.update(s2, s2Fell, dip, NONE, 0.0, t);
    }

    private void run(boolean s2, double sec) {
        double end = t + sec;
        while (t < end - 1e-9) {
            step(s2, false, false);
        }
    }

    @Test
    public void p1EmptyForJamTimeStartsUnjamCyclesThenAlertsWithTheCountKept() {
        counter.seed(P, P);
        step(false, false, false);
        assertEquals(IndexerLogic.State.STAGING, idx.state());
        run(false, Indexer.JAM_P1_EMPTY_SEC - 0.05);
        assertEquals(IndexerLogic.State.STAGING, idx.state());
        run(false, 0.1);
        assertEquals(IndexerLogic.State.JAM_REVERSE, idx.state());
        assertTrue(idx.indexerPower() < 0.0);
        assertTrue(idx.jammed());
        // Two reverse-then-forward cycles with P1 never filling: JAM_ALERT, held kept (never lowered by an empty P1).
        double cycle = Indexer.UNJAM_REVERSE_SEC + Indexer.UNJAM_FORWARD_SEC;
        run(false, Indexer.UNJAM_CYCLES * cycle + 0.1);
        assertEquals(IndexerLogic.State.JAM_ALERT, idx.state());
        assertEquals(0.0, idx.indexerPower(), 1e-9);
        assertEquals(2, counter.held());
    }

    @Test
    public void unjamEndsWhenP1Fills() {
        counter.seed(P);
        run(false, Indexer.JAM_P1_EMPTY_SEC + 0.05);
        assertEquals(IndexerLogic.State.JAM_REVERSE, idx.state());
        run(false, Indexer.UNJAM_REVERSE_SEC + 0.02);
        assertEquals(IndexerLogic.State.JAM_FORWARD, idx.state());
        step(true, false, false);
        assertEquals(IndexerLogic.State.HOLD, idx.state());
        assertFalse(idx.jammed());
        assertEquals(1, counter.held());
    }

    @Test
    public void noJamWithNothingHeld() {
        run(false, 2.0);
        assertEquals(IndexerLogic.State.IDLE, idx.state());
    }

    @Test
    public void misfeedRetriesOnceThenJams() {
        counter.seed(P, P);
        step(true, false, false);
        idx.requestShot();
        step(true, false, false);
        assertEquals(IndexerLogic.State.GATE_OPEN, idx.state());
        run(true, Indexer.MISFEED_SEC + 0.02);
        assertEquals(IndexerLogic.State.MISFEED_REVERSE, idx.state());
        assertTrue(idx.indexerPower() < 0.0);
        run(true, 0.12);
        // The retry opens the gate again by itself.
        assertEquals(IndexerLogic.State.GATE_OPEN, idx.state());
        run(true, Indexer.MISFEED_SEC + 0.02);
        assertEquals(IndexerLogic.State.JAM_ALERT, idx.state());
        // The stuck ball keeps P1 full: the alert stays open and the gate does not cycle again, even with fire held.
        for (int i = 0; i < 50; i++) {
            idx.requestShot();
            step(true, false, false);
        }
        assertEquals(IndexerLogic.State.JAM_ALERT, idx.state());
        assertFalse(idx.gateOpen());
        assertEquals(2, counter.held());
        // The driver clears it (P1 empties): the alert ends, the count stays.
        step(false, false, false);
        assertFalse(idx.state() == IndexerLogic.State.JAM_ALERT);
        assertEquals(2, counter.held());
    }

    /** Opens the gate on a staged ball and drops S2 a little later (the ball leaves P1). */
    private void shoot() {
        step(true, false, false);
        idx.requestShot();
        step(true, false, false);
        assertEquals(IndexerLogic.State.GATE_OPEN, idx.state());
        step(true, false, false);
        step(false, true, false);
    }

    @Test
    public void normalShotWithADipIsConfirmed() {
        counter.seed(P, P);
        shoot();
        step(false, false, true);
        boolean completed = false;
        for (int i = 0; i < 60 && !completed; i++) {
            step(false, false, false);
            completed = idx.shotCompleted();
        }
        assertTrue(completed);
        assertEquals(1, idx.lastShot().popped);
        assertEquals(1, counter.held());
        assertEquals(0, counter.unconfirmed());
    }

    @Test
    public void edgeWithoutADipWaitsForTheLateWindowThenStaysUnconfirmed() {
        counter.seed(P, P);
        shoot();
        double gateOpenedAt = t - 2 * DT;
        while (!idx.shotCompleted() && t < gateOpenedAt + 1.0) {
            step(false, false, false);
        }
        assertTrue(idx.shotCompleted());
        // The window ran to the late length (0.5 s), not the normal 0.3 s.
        assertTrue(t - gateOpenedAt >= Indexer.SHOT_WINDOW_LATE_SEC - 0.02);
        assertEquals(1, counter.held());
        assertEquals(1, counter.unconfirmed());
        assertEquals(2, counter.limitCount());
    }

    @Test
    public void aLateDipInsideTheExtendedWindowConfirms() {
        counter.seed(P, P);
        shoot();
        double gateOpenedAt = t - 2 * DT;
        while (t < gateOpenedAt + 0.40) {
            step(false, false, false);
        }
        assertFalse(idx.shotCompleted());
        step(false, false, true);  // late dip at about 0.4 s
        while (!idx.shotCompleted() && t < gateOpenedAt + 1.0) {
            step(false, false, false);
        }
        assertEquals(0, counter.unconfirmed());
        assertEquals(1, counter.held());
    }

    @Test
    public void firingWhileIntakingCountsTheBallTheRollerPushesInDuringTheShotWindow() {
        counter.seed(P, P);
        shoot();
        step(false, false, true);
        while (idx.state() == IndexerLogic.State.GATE_OPEN) {
            step(false, false, false);
        }
        assertEquals(IndexerLogic.State.SHOT_WINDOW, idx.state());
        assertEquals(0.0, idx.indexerPower(), 1e-9);
        // The roller still runs forward (RB held): the S1 entry counts even with the indexer stopped.
        BallCounter.Feed feed = BallCounter.feedFrom(idx.indexerPower(), 1.0);
        assertEquals(BallCounter.Feed.FORWARD, feed);
        assertEquals(BallCounter.Entry.COUNTED, counter.onS1Entry(P, feed, false, t));
        while (!idx.shotCompleted() && t < 2.0) {
            step(false, false, false);
        }
        assertEquals(2, counter.held());  // 2 - 1 shot + 1 new
    }

    @Test
    public void purgePassResetsHeldAndFailGoesToJamAlert() {
        counter.seed(P, P);
        idx.startPurge(t);
        step(false, false, false);
        assertEquals(IndexerLogic.State.PURGE, idx.state());
        assertTrue(idx.gateOpen());
        assertTrue(idx.indexerPower() > 0.0);
        double started = t;
        while (idx.purging() && t < started + 2.0) {
            step(false, false, false);
        }
        assertFalse(idx.purging());
        assertTrue(t - started >= Indexer.PURGE_SEC - 0.02);
        idx.finishPurge(true, t);
        assertEquals(0, counter.held());
        assertTrue(counter.suspect());

        BallCounter c2 = new BallCounter();
        c2.seed(P, P);
        IndexerLogic i2 = new IndexerLogic(c2);
        i2.startPurge(0.0);
        i2.finishPurge(false, 1.0);
        assertEquals(IndexerLogic.State.JAM_ALERT, i2.state());
        assertEquals(2, c2.held());
    }
}
