package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

public class LiftMachineTest {
    private LiftMachine m;
    private LiftMachine.In in;
    private SuperState s;

    @Before
    public void setUp() {
        m = new LiftMachine();
        in = new LiftMachine.In();
        s = new SuperState();
    }

    private void at(double t) {
        in.tS = t;
        m.update(in, s);
    }

    private long counts(double heightM) {
        return Math.round(heightM * LiftMachine.COUNTS_PER_M);
    }

    @Test
    public void nothingMovesInInitAndTheConfirmSetsTheZero() {
        in.rawCounts = 1234;
        at(0.0);
        assertEquals(LiftMachine.Drive.OFF, m.drive());
        assertEquals(0.0, m.power(), 0.0);
        assertEquals(SuperState.Lift.ZERO_UNKNOWN, m.state());
        in.initConfirm = true;
        at(0.02);
        assertTrue(m.zeroValid());
        assertEquals(1234, m.zeroCounts());
        assertTrue(s.liftZeroValid);
    }

    @Test
    public void afterStartAnUnknownZeroPushesDownUntilStill() {
        in.started = true;
        in.countsPerS = -500.0;
        at(0.0);
        assertEquals(SuperState.Lift.REZERO, m.state());
        assertEquals(LiftMachine.Drive.POWER, m.drive());
        assertTrue(m.power() < 0.0);
        in.countsPerS = 0.0;
        in.rawCounts = -40;
        at(0.1);
        at(0.1 + m.rezeroStillS);
        assertTrue(m.zeroValid());
        assertEquals(-40, m.zeroCounts());
        assertEquals(SuperState.Lift.DOWN, m.state());
    }

    @Test
    public void aRezeroWithNoStillTimesOut() {
        in.started = true;
        in.countsPerS = -500.0;
        double t = 0.0;
        while (t < m.rezeroTimeoutS + 0.1) {
            at(t);
            if (m.refusal() == Refusal.WAIT_TIMEOUT) {
                break;
            }
            t += 0.02;
        }
        assertEquals(Refusal.WAIT_TIMEOUT, m.refusal());
        assertEquals(0.0, m.power(), 0.0);
        assertFalse(m.zeroValid());
    }

    @Test
    public void anEncoderWithNoCountsGivesNoZero() {
        in.started = true;
        double top = 0.0;
        for (double t = 0.0; t < 5.0; t += 0.02) {
            at(t);
            top = Math.max(top, m.power());
            assertFalse(m.zeroValid());
            assertFalse(m.down());
        }
        assertTrue("it tried to lift before giving up", top > 0.0);
        assertEquals(0.0, m.power(), 0.0);
    }

    /** The push is a travel limit too: slow loops must not stretch it. */
    @Test
    public void slowLoopsDoNotLengthenTheUpwardPush() {
        in.started = true;
        double pushed = 0.0;
        for (double t = 0.0; t < 5.0; t += 0.15) {
            at(t);
            pushed += m.power() > 0.0 ? 0.15 : 0.0;
        }
        assertTrue(m.noCounts());
        assertTrue("pushed " + pushed, pushed <= m.rezeroProbeS + 0.15);
    }

    @Test
    public void aRaiseWithNoCountsDropsTheConfirmedZeroAndIsNotDown() {
        in.initConfirm = true;
        at(0.0);
        in.initConfirm = false;
        in.started = true;
        in.upHold = true;
        for (double t = 0.02; t < 2.0 * m.moveTimeoutS; t += 0.02) {
            at(t);
        }
        assertFalse(m.zeroValid());
        assertFalse(m.down());
        assertEquals(SuperState.Lift.ZERO_UNKNOWN, m.state());
        assertEquals(LiftMachine.Drive.OFF, m.drive());
        assertTrue(m.noCounts());
    }

    @Test
    public void aDeviceDropoutAfterARaiseStartsKeepsTheZero() {
        m.setZero(0);
        in.started = true;
        in.upHold = true;
        at(0.0);
        in.fresh = false;
        for (double t = 0.02; t < 1.0; t += 0.02) {
            at(t);
        }
        in.fresh = true;
        at(1.0);
        assertTrue(m.zeroValid());
        assertFalse(m.noCounts());
    }

    /** A raise that counts for 0.6 s. */
    private void raiseThatCounts() {
        m.setZero(0);
        in.started = true;
        in.upHold = true;
        for (int k = 0; k <= 30; k++) {
            in.rawCounts = k * 12;
            at(k * 0.02);
        }
    }

    @Test
    public void aLiftThatSinksWithItsPowerCutAfterARaiseKeepsTheZero() {
        raiseThatCounts();
        in.upSent = false;
        in.rawCounts = 0;
        at(0.62);
        at(0.64);
        assertTrue(m.zeroValid());
        assertFalse(m.noCounts());
    }

    @Test
    public void aLiftThatSinksInADropoutAfterARaiseKeepsTheZero() {
        raiseThatCounts();
        in.fresh = false;
        at(0.62);
        in.fresh = true;
        in.upSent = false;
        in.rawCounts = 0;
        at(1.0);
        assertTrue(m.zeroValid());
        assertFalse(m.noCounts());
    }

    @Test
    public void aLiftRestingOnTheBottomZerosAfterAShortLift() {
        in.started = true;
        double t = 0.0;
        for (; t < 3.0 && !m.zeroValid(); t += 0.02) {
            at(t);
            // a healthy lift on its bottom stop: counts only when pushed up, and back down
            long step = m.power() > 0.0 ? 40 : m.power() < 0.0 && in.rawCounts > 0 ? -40 : 0;
            in.rawCounts = Math.max(0, in.rawCounts + step);
            in.countsPerS = step * 50.0;
        }
        assertTrue(m.zeroValid());
        assertEquals(0, m.zeroCounts());
        assertEquals(SuperState.Lift.DOWN, m.state());
    }

    @Test
    public void noRezeroWhileTheShovelIsOut() {
        in.started = true;
        in.shovelClear = false;
        at(0.0);
        assertEquals(LiftMachine.Drive.OFF, m.drive());
        assertEquals(SuperState.Lift.ZERO_UNKNOWN, m.state());
    }

    @Test
    public void raiseOnlyWhenStill() {
        m.setZero(0);
        in.started = true;
        in.upHold = true;
        in.robotSpeedMps = 2.0 * m.manualStillMps;
        at(0.0);
        assertEquals(m.downM, m.goalM(), 0.0);
        in.robotSpeedMps = 0.0;
        at(0.02);
        assertEquals(m.upM, m.goalM(), 0.0);
        assertEquals(SuperState.Lift.MOVING, m.state());
        in.rawCounts = counts(m.upM);
        at(0.5);
        assertEquals(SuperState.Lift.UP, m.state());
    }

    @Test
    public void theGoalIsClampedToTheSoftRange() {
        m.setZero(0);
        in.started = true;
        m.upM = 10.0;
        in.upHold = true;
        at(0.0);
        assertEquals(LiftMachine.SOFT_HIGH_M, m.goalM(), 0.0);
    }

    @Test
    public void forcedDownAlwaysLowers() {
        m.setZero(0);
        in.started = true;
        in.upHold = true;
        in.forceDown = true;
        at(0.0);
        assertEquals(m.downM, m.goalM(), 0.0);
    }

    @Test
    public void theShovelOutHoldsTheLiftWhereItIs() {
        m.setZero(0);
        in.started = true;
        in.rawCounts = counts(0.002);
        in.shovelClear = false;
        in.upHold = true;
        at(0.0);
        assertEquals(Refusal.LIFT_SHOVEL_OUT, m.refusal());
        assertEquals(0.002, m.goalM(), 1e-3);
    }

    /** Runs a move down that stands still at {@code heightM}; returns the time after 1 s. */
    private double stalledDown(double heightM) {
        m.setZero(0);
        in.started = true;
        in.rawCounts = counts(heightM);
        double t = 0.0;
        for (; t < 1.0 && m.zeroValid(); t += 0.02) {
            at(t);
        }
        return t;
    }

    @Test
    public void aMoveDownThatStallsJustAboveTheStopSeatsAndReadsDown() {
        double t = stalledDown(0.0098);
        assertTrue("within the still time", t <= m.rezeroStillS + 0.05);
        assertEquals(SuperState.Lift.REZERO, m.state());
        assertTrue(m.power() < 0.0);
        in.countsPerS = -500.0;
        at(t);
        in.countsPerS = 0.0;
        in.rawCounts = 12;
        at(t + 0.1);
        at(t + 0.1 + m.rezeroStillS);
        assertEquals(SuperState.Lift.DOWN, m.state());
        assertEquals(12, m.zeroCounts());
    }

    @Test
    public void aJamHigherUpKeepsItsZero() {
        stalledDown(0.05);
        assertTrue(m.zeroValid());
        assertEquals(SuperState.Lift.MOVING, m.state());
    }

    @Test
    public void aRaiseThatNeverArrivesTimesOutAndStaysDown() {
        m.setZero(0);
        in.started = true;
        in.upHold = true;
        boolean timedOut = false;
        for (double t = 0.0; t < 3.0 * m.moveTimeoutS; t += 0.02) {
            in.rawCounts = t > 0.0 ? counts(0.05) : 0; // it counts, then jams partway
            at(t);
            timedOut |= m.refusal() == Refusal.WAIT_TIMEOUT;
            if (timedOut) {
                assertEquals(m.downM, m.goalM(), 0.0);
            }
        }
        assertTrue(timedOut);
        in.upHold = false;
        at(10.0);
        in.upHold = true;
        at(10.04);
        assertEquals("a new ask tries again", m.upM, m.goalM(), 0.0);
    }

    @Test
    public void staleEncoderDataNeverMovesOrZeros() {
        in.started = true;
        in.fresh = false;
        in.initConfirm = true;
        at(0.0);
        assertFalse(m.zeroValid());
        assertEquals(LiftMachine.Drive.OFF, m.drive());
        assertFalse(s.liftKnown);
    }

    @Test
    public void aRezeroAskDropsTheZero() {
        m.setZero(0);
        in.started = true;
        in.rezeroAsked = true;
        at(0.0);
        assertEquals(SuperState.Lift.REZERO, m.state());
    }

    @Test
    public void disabledHoldsStill() {
        m.setZero(0);
        in.started = true;
        in.disabled = true;
        in.upHold = true;
        at(0.0);
        assertEquals(LiftMachine.Drive.OFF, m.drive());
    }
}
