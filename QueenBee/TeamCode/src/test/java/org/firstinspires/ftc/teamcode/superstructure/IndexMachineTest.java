package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.junit.Before;
import org.junit.Test;

public class IndexMachineTest {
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

    private void run(double seconds) {
        for (double end = t + seconds; t < end; ) {
            step();
        }
    }

    /** One gate turn that lets nothing out. */
    private void emptyTurn() {
        in.feeding = true;
        run(0.1);
        in.feeding = false;
        for (int i = 0; i < 10 && s.countKnown; i++) {
            step();
        }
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
    public void theFourthBallTurnsTheRollerBackForAMoment() {
        known(3);
        in.collect = true;
        step();
        assertTrue(m.intakePower() > 0.0);
        in.s1PassStart = true;
        step();
        assertEquals(4, s.heldCount);
        assertEquals(m.intakeReversePower, m.intakePower(), 1e-9);
        for (int i = 0; i < 15; i++) {
            step();
        }
        assertEquals(0.0, m.intakePower(), 1e-9);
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
    public void theFourthBallOfATrainStopsTheIntakeWhileItStillPasses() {
        known(2);
        in.collect = true;
        in.s1PassStart = true;
        step();
        assertEquals("the last ball comes in slowly", m.lastBallPower, m.intakePower(), 1e-9);
        ticks += 3.0 * m.pass.passLenPollenTicks;
        step();
        assertEquals(4, s.heldCount);
        assertEquals("a fifth that touches it goes back out", m.intakeReversePower, m.intakePower(), 0.0);
    }

    @Test
    public void aHoleInABallIsNotASecondBall() {
        known(0);
        in.collect = true;
        in.intakeTicks = 0.0;
        pass(BallType.POLLEN, 5.0);
        in.s1PassStart = true;
        ticks += 5.0;
        step();
        assertEquals(1, s.heldCount);
    }

    @Test
    public void aLongPassNeverCountsPastTheFreeSpace() {
        known(2);
        in.collect = true;
        pass(BallType.POLLEN, 4.0 * m.pass.passLenPollenTicks);
        assertEquals(in.countCap, s.heldCount);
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
        run(m.holeS);
        assertEquals(0.0, m.indexerPower(), 0.0);
        assertTrue("it may rest with a hole on the beam", s.ballStaged);
        assertTrue(s.countKnown);
        emptyTurn();
        assertFalse("a ball may be stuck aboard", s.countKnown);
        in.s2Blocked = true;
        in.s2Rising = true;
        step();
        assertEquals(SuperState.Index.HOLDING, m.state());
        assertTrue(s.ballStaged);
        assertTrue("S2 found it", s.countKnown);
        assertEquals(1, s.heldCount);
    }

    @Test
    public void aFailedStagingIsPurgedToZeroWithoutACollect() {
        known(2);
        run(m.holeS + 0.04);
        emptyTurn();
        assertFalse(s.countKnown);
        assertEquals("back first, so a hole leaves the beam", m.indexerReversePower, m.indexerPower(), 0.0);
        run(m.purgeBackS);
        assertEquals("the lane runs", m.indexerForwardPower, m.indexerPower(), 0.0);
        assertEquals("the intake does not", 0.0, m.intakePower(), 0.0);
        t += m.purgeS;
        step();
        assertTrue(s.countKnown);
        assertEquals(0, s.heldCount);
    }

    @Test
    public void stagingRunsTheIntakeForABallInTheThroat() {
        known(1);
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
        t += m.throatS;
        step();
        assertEquals(m.nextBallPower, m.intakePower(), 0.0);
    }

    @Test
    public void theRollerClearsTheThroatAfterCollecting() {
        known(1);
        in.s2Blocked = true;
        in.collect = true;
        step();
        in.collect = false;
        step();
        assertEquals(m.nextBallPower, m.intakePower(), 0.0);
        t += m.throatClearS;
        step();
        assertEquals(0.0, m.intakePower(), 0.0);
    }

    @Test
    public void theLaneTurnsWhileCollectingBehindAStagedBall() {
        known(1);
        in.s2Blocked = true;
        in.collect = true;
        step();
        step();
        assertTrue(m.indexerPower() > 0.0);
    }

    @Test
    public void aPassUnderASlippingRollerIsOneBall() {
        known(0);
        in.collect = true;
        in.spinUp = true;
        pass(BallType.POLLEN, 5.0 * m.pass.passLenPollenTicks);
        assertEquals(1, s.heldCount);
    }

    @Test
    public void aPackedLaneCountsItsBalls() {
        known(0);
        in.collect = true;
        in.s1PassStart = true;
        in.s1Present = true;
        in.s2Blocked = true;
        in.vote = BallType.OWN_NECTAR;
        for (int i = 0; i < 10; i++) {
            step();
        }
        assertEquals(3, s.heldCount);
        in.s1Present = false;
        in.s1PassEnd = true;
        step();
        assertEquals("the end of the pass adds none", 3, s.heldCount);
    }

    @Test
    public void aQuietPurgeMakesAnUnknownCountZero() {
        in.collect = true;
        step();
        assertEquals(SuperState.Index.COLLECTING, m.state());
        assertEquals("no new ball while the count is unknown", 0.0, m.intakePower(), 0.0);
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

    /** Four at rest, the last one on S1 so its pass stays open, and the front one with a hole on the beam. */
    @Test
    public void aFullLaneWithAHoleOnTheBeamIsStagedAndStaysFour() {
        known(3);
        in.s1PassStart = true;
        in.s1Present = true;
        for (int i = 0; i < 100; i++) {
            step();
            ticks += 20.0; // the lane slips under the held balls
            assertEquals(4, s.heldCount);
            assertTrue(s.countKnown);
        }
        assertEquals(SuperState.Index.TYPING, m.state());
        assertTrue(s.ballStaged);
    }

    @Test
    public void twoHolesOfOneBallAreOneShotAndTwoBallsAreTwo() {
        for (double gapS : new double[] {0.04, 0.12}) {
            known(4);
            in.feeding = true;
            in.s2Falling = true;
            step();
            run(gapS - 0.03);
            in.s2Falling = true;
            step();
            assertEquals(gapS < m.sameBallS ? 3 : 2, s.heldCount);
            in.feeding = false;
            run(0.2);
        }
    }

    @Test
    public void anUnseenBallGetsThreeGateTurnsAtMost() {
        known(1);
        int turns = 0;
        for (int i = 0; i < 20; i++) {
            run(m.holeS + 0.1);
            if (!s.ballStaged) {
                break;
            }
            emptyTurn();
            turns++;
            in.s2Blocked = true; // the back turn shows it
            step();
            in.s2Blocked = false;
            assertEquals("the old count comes back", 1, s.heldCount);
        }
        assertEquals(IndexMachine.MAX_EMPTY_TURNS, turns);
    }
}
