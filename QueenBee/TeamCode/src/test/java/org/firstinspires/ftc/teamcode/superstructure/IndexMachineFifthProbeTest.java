package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.junit.Before;
import org.junit.Test;

public class IndexMachineFifthProbeTest {
    private IndexMachine m;
    private SuperState s;
    private IndexMachine.In in;
    private double t;
    private double ticks;

    @Before
    public void setUp() {
        m = new IndexMachine();
        s = new SuperState();
        in = new IndexMachine.In();
        m.reset(s);
        t = 0.0;
        ticks = 0.0;
    }

    @Test
    public void ballsAreTypedAt036Power() {
        // under the volt limit on any battery, so the limit never changes the sorting speed
        assertEquals(0.36, m.indexerForwardPower * m.typeSpeedFrac, 1e-9);
        assertTrue(0.36 < IndexerOutputs.FALLBACK_FORWARD_POWER);
    }

    private void step() {
        in.tS = t;
        in.rollerTicks = ticks;
        m.update(in, s);
        in.s1PassStart = false;
        in.s1PassEnd = false;
        in.s2Rising = false;
        in.s2Falling = false;
        in.freshSample = false;
        in.countEntry = -1;
        t += 0.02;
    }

    private void known(int n) {
        in.countEntry = n;
        step();
    }

    private void pass(BallType vote, double lengthTicks) {
        in.s1PassStart = true;
        step();
        ticks += lengthTicks;
        in.vote = vote;
        in.s1PassEnd = true;
        step();
    }

    @Test
    public void theCountEntryMakesTheCountKnown() {
        assertFalse(s.countKnown);
        assertEquals(4, s.limitCount());
        known(2);
        assertTrue(s.countKnown);
        assertEquals(2, s.heldCount);
        assertEquals(BallType.UNKNOWN, s.queue.head());
    }

    @Test
    public void s1CountsAtTheStartAndTypesAtTheEnd() {
        known(0);
        in.collect = true;
        in.s1PassStart = true;
        step();
        assertTrue(m.ballEntered());
        assertEquals(1, s.heldCount);
        assertEquals(SuperState.Index.TYPING, m.state());
        assertEquals(m.indexerForwardPower * m.typeSpeedFrac, m.indexerPower(), 1e-9);
        ticks += m.pass.passLenPollenTicks;
        in.vote = BallType.POLLEN;
        in.s1PassEnd = true;
        step();
        assertEquals(1, s.heldCount);
        assertEquals(BallType.POLLEN, s.queue.type(0));
    }

    @Test
    public void aLongPassAddsOneMore() {
        known(0);
        in.collect = true;
        pass(BallType.POLLEN, 2.0 * m.pass.passLenPollenTicks);
        assertEquals(2, s.heldCount);
        assertEquals(BallType.POLLEN, s.queue.type(1));
    }

    @Test
    public void fiveBallsCloseTogetherCountFourAndStopTheIntake() {
        known(0);
        in.collect = true;
        for (int i = 0; i < 5; i++) {
            pass(BallType.POLLEN, m.pass.passLenPollenTicks);
        }
        assertEquals(4, s.heldCount);
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
    }

    @Test
    public void aBallThatStaysOnS1IsCountedOnce() {
        known(0);
        in.collect = true;
        in.s1PassStart = true;
        step();
        for (int i = 0; i < 100; i++) {
            in.s1Present = true;
            step();
        }
        assertEquals(1, s.heldCount);
        assertEquals(0, m.hidden());
    }

    @Test
    public void aPassLongerThanItsBallRaisesTheLimitButNotTheCount() {
        known(2);
        in.collect = true;
        in.intakeTicks = 0.0;
        step();
        in.s1PassStart = true;
        step();
        assertEquals(3, s.heldCount);
        assertEquals("the intake holds while the last ball but one passes", 0.0, m.intakePower(), 0.0);
        in.intakeTicks = 60.0; // 62 mm of roller travel, with the 30 mm from the mouth a second ball fits
        step();
        assertEquals("a wedged lane: no ball passes", 0, m.hidden());
        in.intakeTicks = 120.0;
        ticks += 20.0;
        step();
        assertEquals(1, m.hidden());
        assertFalse("not yet told", m.heldByLimit());
        t += m.heldTellS;
        step();
        assertTrue(m.heldByLimit());
        assertEquals(3, s.heldCount);
    }

    @Test
    public void aCleanPurgeForgetsTheUnreadBalls() {
        known(0);
        in.intakeTicks = 0.0;
        in.collect = true;
        step();
        in.s1PassStart = true;
        step();
        ticks += 200.0; // more lane travel than four balls need
        step();
        in.s1PassEnd = true;
        step();
        assertTrue(m.hidden() > 0);
        s.queue.clear();
        s.heldCount = 0;
        s.countKnown = false;
        step();
        t += m.purgeS;
        step();
        assertTrue(s.countKnown);
        assertEquals(0, m.hidden());
    }

    @Test
    public void aThirdBallInAWideWindowDoesNotTellThePlannerFull() {
        known(2);
        in.intakeTicks = 0.0;
        in.collect = true;
        step();
        in.s1PassStart = true;
        step();
        for (int i = 0; i < 9; i++) { // 65 mm of travel, the window by the CAD
            ticks += 5.0;
            in.intakeTicks += 7.0;
            step();
            assertFalse(m.heldByLimit());
        }
        in.s1PassEnd = true;
        step();
        assertEquals(3, s.heldCount);
        assertEquals(0, m.hidden());
        assertFalse(m.heldByLimit());
    }

    @Test
    public void aSlowLoopCollectsSlower() {
        known(0);
        in.collect = true;
        step();
        step();
        double fast = m.intakePower();
        t += 0.03;
        step();
        assertEquals(m.nextBallPower, fast, 0.01);
        assertTrue(m.intakePower() < 0.25 && m.intakePower() >= m.lastBallPower);
    }

    @Test
    public void aSecondSampleAtP1TypesAnUnknownBall() {
        known(0);
        in.collect = true;
        pass(BallType.UNKNOWN, m.pass.passLenPollenTicks);
        assertEquals(BallType.UNKNOWN, s.queue.type(0));
        in.s1Present = true;
        in.freshSample = true;
        in.sampleType = BallType.OWN_NECTAR;
        step();
        assertEquals(BallType.OWN_NECTAR, s.queue.type(0));
    }

    @Test
    public void opponentNectarIsRejectedForTheFullRejectTime() {
        known(1);
        in.collect = true;
        pass(BallType.OPPONENT_NECTAR, m.pass.passLenNectarTicks);
        assertEquals("the rejected ball is not held", 1, s.heldCount);
        assertEquals(SuperState.Index.REJECT, m.state());
        assertEquals(m.rejectReversePower, m.intakePower(), 0.0);
        double start = t;
        while (t < start + m.rejectS - 0.05) {
            step();
            assertEquals(SuperState.Index.REJECT, m.state());
        }
        t = start + m.rejectS + 0.05;
        step();
        assertTrue(m.state() != SuperState.Index.REJECT);
    }

    @Test
    public void aReversePassTakesTheBallBackOut() {
        known(2);
        in.reverseRoller = true;
        pass(BallType.POLLEN, m.pass.passLenPollenTicks);
        assertEquals(1, s.heldCount);
        assertEquals(m.intakeReversePower, m.intakePower(), 0.0);
        in.reverseRoller = false;
    }

    @Test
    public void s2FallingWhileFeedingPopsTheHead() {
        known(0);
        in.collect = true;
        pass(BallType.OWN_NECTAR, m.pass.passLenNectarTicks);
        pass(BallType.POLLEN, m.pass.passLenPollenTicks);
        in.feeding = true;
        in.s2Falling = true;
        step();
        assertTrue(m.ballOut());
        assertEquals("the first ball in left", BallType.POLLEN, s.queue.head());
        assertEquals(1, s.heldCount);
        assertEquals(m.indexerForwardPower, m.indexerPower(), 0.0);
    }

    @Test
    public void heldNeverGoesBelowZero() {
        known(0);
        in.feeding = true;
        for (int k = 0; k < 3; k++) {
            in.s2Falling = true;
            step();
        }
        assertEquals(0, s.heldCount);
    }

    @Test
    public void aStagedBallWithAnEmptyCountGoesUpToOneOnly() {
        known(0);
        in.s2Rising = true;
        step();
        assertEquals(1, s.heldCount);
        in.s2Rising = true;
        step();
        assertEquals("only an empty count re-anchors", 1, s.heldCount);
    }

    @Test
    public void fourHeldAsksForGateAndStopsTheIntake() {
        known(4);
        in.collect = true;
        in.s2Blocked = true;
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
        assertEquals(SuperState.Index.HOLDING, m.state());
    }

    @Test
    public void theCountCapLowersTheLimit() {
        known(3);
        in.collect = true;
        in.s2Blocked = true;
        in.countCap = 3;
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
        in.s1PassStart = true;
        step();
        assertEquals("no fourth ball counted at a cap of 3", 3, s.heldCount);
    }

    @Test
    public void stagingRunsTheIndexerUntilS2OrTheTimeout() {
        known(1);
        step();
        assertEquals(SuperState.Index.STAGING, m.state());
        assertEquals(m.indexerForwardPower, m.indexerPower(), 0.0);
        t += m.stageTimeoutS;
        step();
        assertEquals(0.0, m.indexerPower(), 0.0);
        in.s2Blocked = true;
        step();
        assertEquals(SuperState.Index.HOLDING, m.state());
        assertTrue(s.ballStaged);
    }

    @Test
    public void aQuietPurgeMakesAnUnknownCountZero() {
        in.collect = true;
        step();
        assertEquals(SuperState.Index.COLLECTING, m.state());
        t += m.purgeS;
        step();
        assertTrue(s.countKnown);
        assertEquals(0, s.heldCount);
    }

    @Test
    public void aDirtyPurgeKeepsTheCountUnknown() {
        in.collect = true;
        step();
        in.s2Blocked = true;
        step();
        in.s2Blocked = false;
        t += m.purgeS;
        step();
        assertFalse(s.countKnown);
        assertEquals(4, s.limitCount());
    }

    @Test
    public void overCurrentInsideTheSkipWindowIsInrushNotABall() {
        in.collect = true;
        step();
        in.overCurrent = true;
        step();
        in.overCurrent = false;
        t += m.purgeS;
        step();
        assertTrue(s.countKnown);
    }

    @Test
    public void aDeviceNotOkGetsNoPower() {
        known(0);
        in.collect = true;
        in.intakeOk = false;
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
        in.intakeOk = true;
        in.indexerOk = false;
        step();
        assertEquals(0.0, m.indexerPower(), 0.0);
    }

    @Test
    public void jamClearingTakesTheState() {
        known(2);
        in.jamClearing = true;
        step();
        assertEquals(SuperState.Index.JAM_CLEAR, m.state());
        assertEquals(SuperState.Index.JAM_CLEAR, s.index);
    }

    @Test
    public void aPurgeWithoutABeamReadingProvesNothing() {
        in.collect = true;
        step();
        in.s2Read = false;
        step();
        in.s2Read = true;
        t += m.purgeS;
        step();
        assertFalse(s.countKnown);
    }

    @Test
    public void withoutABeamReadingTheIndexerPushesNothingAtTheClosedGate() {
        known(2);
        in.collect = true;
        in.s2Read = false;
        for (int i = 0; i < 20; i++) {
            step();
            assertEquals(0.0, m.indexerPower(), 0.0);
        }
        in.feeding = true;
        step();
        assertEquals(m.indexerForwardPower, m.indexerPower(), 0.0);
    }
}
