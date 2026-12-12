package org.firstinspires.ftc.teamcode.queenbee.logic.indexer;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Count;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.junit.Test;

/** Indexer count and FIFO (sensors.md count model), and the G407 limit of 4. */
public class BallCounterTest {
    private static final BallType P = BallType.POLLEN;
    private static final BallType N = BallType.OWN_NECTAR;

    @Test
    public void entriesQueueInOrderAndShotsPopTheHead() {
        BallCounter c = new BallCounter();
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(N, true, false, 0.0));
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(P, true, false, 0.1));
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(P, true, false, 0.2));
        assertEquals(3, c.held());
        assertEquals("NPP", c.mix());
        assertEquals(N, c.head());

        BallCounter.ShotResult r = c.applyShotWindow(1, 1);
        assertEquals(1, r.popped);
        assertEquals(N, r.types.get(0));
        assertEquals(2, c.held());
        assertEquals(P, c.head());
        assertEquals("PP", c.mix());
    }

    @Test
    public void seedSetsPreloadsHeadFirst() {
        BallCounter c = new BallCounter();
        c.seed(P, N, P, P);
        assertEquals(4, c.held());
        assertEquals("PNPP", c.mix());
        int[] tc = c.typeCounts();
        assertEquals(3, tc[0]);
        assertEquals(1, tc[1]);
    }

    @Test
    public void gateWindowAccountingFollowsTheEcuTable() {
        BallCounter c = new BallCounter();
        c.seed(P, P, P, P);
        // e=1, c=0: held drops, one unconfirmed.
        BallCounter.ShotResult r = c.applyShotWindow(1, 0);
        assertEquals(1, r.popped);
        assertEquals(0, r.confirmed);
        assertEquals(3, c.held());
        assertEquals(1, c.unconfirmed());
        assertEquals(4, c.limitCount());
        assertFalse(c.suspect());
        // e=1, c=2: a late confirmation clears the old one too.
        r = c.applyShotWindow(1, 2);
        assertEquals(2, r.confirmed);
        assertEquals(0, c.unconfirmed());
        assertEquals(2, c.held());
        assertFalse(r.suspectRaised);
        // e=0, c=1: a dip with nothing to confirm raises suspect and never lowers held.
        r = c.applyShotWindow(0, 1);
        assertEquals(0, r.popped);
        assertTrue(r.suspectRaised);
        assertTrue(c.suspect());
        assertEquals(2, c.held());
    }

    @Test
    public void heldNeverGoesBelowZero() {
        BallCounter c = new BallCounter();
        c.seed(P);
        BallCounter.ShotResult r = c.applyShotWindow(2, 2);
        assertEquals(1, r.popped);
        assertEquals(0, c.held());
    }

    @Test
    public void opponentNectarAndUnclearHueAreRejected() {
        BallCounter c = new BallCounter();
        assertEquals(BallCounter.Entry.REJECT, c.onS1Entry(BallType.OPPONENT_NECTAR, true, false, 0.0));
        assertEquals(Count.REJECT_UNCLEAR ? BallCounter.Entry.REJECT : BallCounter.Entry.COUNTED,
                c.onS1Entry(BallType.UNKNOWN, true, false, 0.1));
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(BallType.UNKNOWN, true, true, 0.2));
        assertEquals(1, c.held());
    }

    @Test
    public void reverseEntryLeavesAReturnTokenSoTheBallIsNotCountedTwice() {
        BallCounter c = new BallCounter();
        c.onS1Entry(P, true, false, 0.0);
        assertEquals(BallCounter.Entry.IGNORED, c.onS1Entry(P, false, false, 0.5));
        assertEquals(1, c.held());
        assertEquals(BallCounter.Entry.RETURN_USED, c.onS1Entry(P, true, false, 0.7));
        assertEquals(1, c.held());
    }

    @Test
    public void flowerTokenCountsAtOnceAndBecomesAHeldBall() {
        BallCounter c = new BallCounter();
        c.seed(P, P);
        c.addFlowerToken(1.0);
        assertEquals(3, c.limitCount());
        assertEquals(2, c.held());
        assertTrue(c.flowerTokenPending());
        assertEquals(BallCounter.Entry.TOKEN_USED, c.onS1Entry(P, true, false, 1.3));
        assertEquals(3, c.limitCount());
        assertEquals(3, c.held());
        assertFalse(c.flowerTokenPending());
    }

    @Test
    public void expiredFlowerTokenStaysCountedAndRaisesSuspect() {
        BallCounter c = new BallCounter();
        c.addFlowerToken(0.0);
        c.update(0.5);
        assertFalse(c.takeTokenExpired());
        c.update(1.2);
        assertTrue(c.takeTokenExpired());
        assertFalse(c.takeTokenExpired());
        assertTrue(c.suspect());
        assertEquals(1, c.limitCount());
        assertFalse(c.flowerTokenPending());
    }

    @Test
    public void fourBallLimitUsesLimitCount() {
        BallCounter c = new BallCounter();
        c.seed(P, P, P);
        assertFalse(c.full());
        assertEquals(1, c.pullsAllowed());
        c.addFlowerToken(0.0);
        assertTrue(c.full());
        assertEquals(0, c.pullsAllowed());

        BallCounter d = new BallCounter();
        d.seed(P, P);
        d.applyShotWindow(1, 0);  // 1 held, 1 unconfirmed
        assertEquals(2, d.limitCount());
        assertTrue(d.gardenStartAllowed(2));
        assertFalse(d.gardenStartAllowed(3));
    }

    @Test
    public void ballRestingAtS1MeansFull() {
        BallCounter c = new BallCounter();
        c.seed(P, P);
        c.onS1Resting();
        assertEquals(Count.MAX_BALLS, c.held());
        assertTrue(c.full());
        assertTrue(c.suspect());
    }

    @Test
    public void reversePulseIsSkippedOnlyForThreeNectarFirst() {
        BallCounter c = new BallCounter();
        c.seed(N, N, N, P);
        assertTrue(c.skipReversePulse());
        c.seed(N, N, N, N);
        assertTrue(c.skipReversePulse());
        c.seed(N, N, P, N);
        assertFalse(c.skipReversePulse());
        c.seed(N, N);
        assertFalse(c.skipReversePulse());
    }

    @Test
    public void purgeIsTheOnlyDownwardResetAndKeepsUnconfirmed() {
        BallCounter c = new BallCounter();
        c.seed(P, P, P);
        c.applyShotWindow(1, 0);
        c.purgePassed();
        assertEquals(0, c.held());
        assertEquals(1, c.unconfirmed());
        assertEquals(1, c.limitCount());
    }

    @Test
    public void stagedBallWithEmptyCountReanchorsUpward() {
        BallCounter c = new BallCounter();
        c.onStagedWithEmptyCount();
        assertEquals(1, c.held());
        assertTrue(c.suspect());
    }
}
