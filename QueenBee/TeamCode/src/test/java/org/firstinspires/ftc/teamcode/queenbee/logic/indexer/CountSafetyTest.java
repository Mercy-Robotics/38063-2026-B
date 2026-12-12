package org.firstinspires.ftc.teamcode.queenbee.logic.indexer;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Count;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Indexer;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Intake;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.junit.Test;

/**
 * The count-safety rules that keep G407 on the high side: the feed rule (roller-fed entries count), the AUTO-to-TeleOp handoff
 * and the restart rule, the double pass, the S3 pocket early count, the purge check's pass condition, and re-anchor rule 1.
 */
public class CountSafetyTest {
    private static final BallType P = BallType.POLLEN;
    private static final BallType N = BallType.OWN_NECTAR;

    // ---- feed ----

    @Test
    public void feedFromThePowers() {
        assertEquals(BallCounter.Feed.FORWARD, BallCounter.feedFrom(0.9, 0.0));
        assertEquals(BallCounter.Feed.FORWARD, BallCounter.feedFrom(0.0, 1.0));
        assertEquals(BallCounter.Feed.STOPPED, BallCounter.feedFrom(0.0, 0.0));
        // The NNNN hold power never counts a held 4th ball again.
        assertTrue(Intake.HOLD_POWER < Count.FEED_MIN_ROLLER_POWER);
        assertEquals(BallCounter.Feed.STOPPED, BallCounter.feedFrom(0.0, Intake.HOLD_POWER));
        assertEquals(BallCounter.Feed.REVERSE, BallCounter.feedFrom(0.0, -0.5));
        assertEquals(BallCounter.Feed.REVERSE, BallCounter.feedFrom(-0.6, 1.0));
    }

    @Test
    public void rollerFedEntryWithTheIndexerStoppedCounts() {
        BallCounter c = new BallCounter();
        c.seed(P, P);
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.0));
        assertEquals(3, c.held());
    }

    @Test
    public void stoppedEntryChangesNothingAndLeavesNoToken() {
        BallCounter c = new BallCounter();
        c.seed(P);
        assertEquals(BallCounter.Entry.IGNORED, c.onS1Entry(P, BallCounter.Feed.STOPPED, false, 0.0));
        assertEquals(1, c.held());
        // No return token: the next forward entry is a new ball.
        assertEquals(BallCounter.Entry.COUNTED, c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.2));
        assertEquals(2, c.held());
    }

    @Test
    public void reverseEntryLeavesAReturnToken() {
        BallCounter c = new BallCounter();
        c.seed(P);
        assertEquals(BallCounter.Entry.IGNORED, c.onS1Entry(P, BallCounter.Feed.REVERSE, false, 0.0));
        assertEquals(BallCounter.Entry.RETURN_USED, c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.3));
        assertEquals(1, c.held());
    }

    // ---- handoff and restart ----

    @Test
    public void snapshotCarriesHeldTypesUnconfirmedAndPendingTokens() {
        BallCounter auto = new BallCounter();
        auto.seed(N, P, P, P);
        auto.applyShotWindow(1, 0);  // one shot, unconfirmed
        auto.addFlowerToken(5.0);     // a pulled ball still on its way
        BallCounter.Snapshot s = auto.snapshot();
        assertEquals(4, s.held);      // 3 held + 1 token
        assertEquals(1, s.unconfirmed);
        assertTrue(s.suspect);

        BallCounter tele = new BallCounter();
        tele.restore(s);
        assertEquals(4, tele.held());
        assertEquals(1, tele.unconfirmed());
        assertEquals(5, tele.limitCount());
        assertEquals("PPP?", tele.mix());
        assertTrue(tele.full());
    }

    @Test
    public void startWithoutAHandoffIsFourUnknownAndSuspect() {
        BallCounter c = new BallCounter();
        c.seedUnknownFull();
        assertEquals(4, c.held());
        assertTrue(c.full());
        assertTrue(c.suspect());
        assertEquals(0, c.pullsAllowed());
        c.seedByDriver(2);
        assertEquals(2, c.held());
        assertTrue(c.suspect());
        c.seedByDriver(9);
        assertEquals(4, c.held());
    }

    // ---- double pass ----

    @Test
    public void aLongPassAddsOneAndARestedPassNever() {
        PassMeter m = new PassMeter();
        m.onRise(1000, P, true);
        assertFalse(m.onFall(1000 + Count.PASS_LEN_POLLEN_TICKS));
        m.onRise(2000, P, true);
        assertTrue(m.onFall(2000 + 2.0 * Count.PASS_LEN_POLLEN_TICKS));
        // NECTAR is longer: a POLLEN double length is not a NECTAR double.
        m.onRise(3000, N, true);
        assertFalse(m.onFall(3000 + 1.4 * Count.PASS_LEN_NECTAR_TICKS));
        // The resting rule marked the pass as used.
        m.onRise(4000, P, true);
        m.markUsed();
        assertFalse(m.onFall(4000 + 3.0 * Count.PASS_LEN_POLLEN_TICKS));
        // A rejected or ignored pass is not measured.
        m.onRise(5000, P, false);
        assertFalse(m.onFall(5000 + 3.0 * Count.PASS_LEN_POLLEN_TICKS));
        // Encoder direction does not matter.
        m.onRise(6000, P, true);
        assertTrue(m.onFall(6000 - 2.0 * Count.PASS_LEN_POLLEN_TICKS));

        BallCounter c = new BallCounter();
        c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.0);
        c.onDoublePass();
        assertEquals(2, c.held());
        assertTrue(c.suspect());
    }

    // ---- S3 pocket early count ----

    @Test
    public void pocketEntriesCountEarlyUntilS1CountsThem() {
        BallCounter c = new BallCounter();
        c.seed(P, P);
        assertTrue(c.gardenStartAllowed(2));
        c.onPocketEntry(0.0);
        c.onPocketEntry(0.1);
        assertEquals(2, c.limitCount());
        assertEquals(4, c.predictedCount());
        assertTrue(c.full());  // stop at a predicted 4
        assertFalse(c.gardenStartAllowed(1));
        c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.5);
        assertEquals(3, c.held());
        assertEquals(4, c.predictedCount());
        c.onS1Entry(P, BallCounter.Feed.FORWARD, false, 0.7);
        assertEquals(4, c.held());
        assertEquals(4, c.predictedCount());
    }

    @Test
    public void anUncountedPocketEntryExpires() {
        BallCounter c = new BallCounter();
        c.onPocketEntry(0.0);
        assertEquals(1, c.predictedCount());
        c.update(Count.POCKET_EARLY_SEC + 0.1);
        assertEquals(0, c.predictedCount());
    }

    // ---- purge check ----

    private static PurgeCheck quietPurge(double intakeA, double indexerA) {
        PurgeCheck p = new PurgeCheck();
        p.start(0.0);
        for (double t = 0.0; t <= Indexer.PURGE_SEC; t += 0.02) {
            p.sample(t, false, false, false, intakeA, indexerA);
        }
        return p;
    }

    @Test
    public void purgePassesOnlyWhenQuietAndAtBaselineCurrent() {
        assertTrue(quietPurge(Indexer.PURGE_INTAKE_BASELINE_A, Indexer.PURGE_INDEXER_BASELINE_A).passed());
        // A wedged ball slipping in the lane loads a motor: fail.
        PurgeCheck wedged = quietPurge(Indexer.PURGE_INTAKE_BASELINE_A,
                Indexer.PURGE_INDEXER_BASELINE_A + Indexer.PURGE_CURRENT_MARGIN_A + 0.5);
        assertFalse(wedged.passed());
        assertEquals("indexer current over baseline", wedged.reason());
        // No current reading cannot prove the lane is empty.
        assertFalse(quietPurge(Double.NaN, Indexer.PURGE_INDEXER_BASELINE_A).passed());
        // A start-up current spike inside the skip time is ignored.
        PurgeCheck p = new PurgeCheck();
        p.start(0.0);
        p.sample(0.02, false, false, false, 20.0, 20.0);
        p.sample(Indexer.PURGE_CURRENT_SKIP_SEC + 0.05, false, false, false, 0.5, 0.5);
        assertTrue(p.passed());
        // Any S1, S2, or flywheel activity fails it.
        PurgeCheck s = new PurgeCheck();
        s.start(0.0);
        s.sample(0.5, true, false, false, 0.5, 0.5);
        assertFalse(s.passed());
        PurgeCheck d = new PurgeCheck();
        d.start(0.0);
        d.sample(0.5, false, false, true, 0.5, 0.5);
        assertFalse(d.passed());
    }

    // ---- re-anchor rule 1 ----

    @Test
    public void stagedWithAnEmptyCountGoesUpToOneOnly() {
        BallCounter c = new BallCounter();
        c.onStagedWithEmptyCount();
        assertEquals(1, c.held());
        assertTrue(c.suspect());
        c.onStagedWithEmptyCount();
        assertEquals(1, c.held());
        c.seed(P, P, P);
        c.onStagedWithEmptyCount();
        assertEquals(3, c.held());
    }
}
