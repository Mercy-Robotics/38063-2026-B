package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Before;
import org.junit.Test;

public class FireMachineTest {
    private static final double DT = 0.01;
    private static final double W = 300.0;

    private FireMachine f;
    private SuperState s;
    private FireMachine.In in;
    private double t;

    @Before
    public void setUp() {
        f = new FireMachine(new GateCrank(), new Escapement());
        s = new SuperState();
        in = new FireMachine.In();
        in.permit = true;
        in.ballStaged = true;
        in.held = 2;
        in.countKnown = true;
        in.headType = BallType.POLLEN;
        in.wheelRadPerS = W;
        in.wheelTargetRadPerS = W;
        in.dtS = DT;
        t = 0.0;
    }

    private void step() {
        t += DT;
        in.tS = t;
        s.clearEvents();
        f.update(in, s);
        in.s2Falling = false;
    }

    /** Asks for a shot until the gate turn starts (the escapement clamps first). */
    private void feed() {
        in.fireAsked = true;
        int guard = 0;
        while (f.state() != SuperState.Fire.FEED_ONE && guard++ < 100) {
            step();
        }
        assertEquals(SuperState.Fire.FEED_ONE, f.state());
    }

    private void dip() {
        in.wheelRadPerS = W * (1.0 - 2.0 * f.dipFracPollen);
        step();
        step();
        in.wheelRadPerS = W;
    }

    /** RT let go, HOLD FIRE, or a closed fire gate before the retry: the turn is over, with no second one. */
    @Test
    public void aRetryNeedsTheShotStillAskedAndAllowed() {
        for (int why = 0; why < 3; why++) {
            setUp();
            feed();
            in.fireAsked = why != 0;
            in.holdFire = why == 1;
            in.permit = why != 2;
            for (int k = 0; k < 300; k++) {
                step();
                assertFalse("case " + why, s.gate == SuperState.Gate.RETRY);
            }
            assertTrue("case " + why, f.gate.closed());
            assertFalse(s.gateFault);
        }
    }

    /** A stuck gate whose shot drops out each time the reverse ends: the second failed turn still faults. */
    @Test
    public void aStuckGateFaultsThoughNoRetryWasAllowed() {
        for (int shot = 0; shot < 2; shot++) {
            feed();
            for (int k = 0; k < 500 && f.gate.state() != GateCrank.State.IDLE && !s.gateFault; k++) {
                in.permit = s.gate != SuperState.Gate.REVERSE;
                step();
                assertFalse(s.gate == SuperState.Gate.RETRY);
            }
            in.permit = true;
            for (int k = 0; k < 200 && f.state() != SuperState.Fire.IDLE && !s.gateFault; k++) {
                step();
            }
            assertEquals("shot " + shot, shot == 1, s.gateFault);
        }
    }

    @Test
    public void aNormalShotIsCountedByS2AndConfirmedByTheDip() {
        feed();
        assertTrue(s.feedWindowOpen);
        assertEquals(SuperState.Gate.TURNING, s.gate);
        in.fireAsked = false;
        dip();
        in.s2Falling = true;
        step();
        assertTrue(f.fired());
        assertTrue(s.ballFired);
        assertEquals(BallType.POLLEN, s.firedPiece);
        assertEquals(1, s.launchCount);
        assertTrue(f.confirmed());
        int guard = 0;
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 500) {
            step();
        }
        assertEquals(SuperState.Fire.RECOVER, f.state());
        assertFalse(s.feedWindowOpen);
        while (f.state() == SuperState.Fire.RECOVER && guard++ < 1000) {
            step();
        }
        assertEquals(SuperState.Fire.IDLE, f.state());
        assertEquals("one ball per feed", 1, s.launchCount);
    }

    @Test
    public void anEdgeWithoutADipStaysUnconfirmed() {
        feed();
        in.fireAsked = false;
        in.s2Falling = true;
        step();
        assertTrue(f.fired());
        assertFalse(f.confirmed());
        int guard = 0;
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 500) {
            step();
        }
        assertFalse(f.confirmed());
        assertEquals(1, s.launchCount);
    }

    @Test
    public void aDipWithoutAnEdgeCountsAndFlagsS2() {
        feed();
        in.fireAsked = false;
        dip();
        boolean dipOnly = false;
        int guard = 0;
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 500) {
            in.ballStaged = false;
            step();
            dipOnly |= f.dipWithoutEdge();
        }
        assertTrue(dipOnly);
        assertEquals(1, s.launchCount);
    }

    @Test
    public void theEdgeCountsOnceEvenIfS2Chatters() {
        feed();
        in.fireAsked = false;
        for (int k = 0; k < 3; k++) {
            in.s2Falling = true;
            step();
        }
        assertEquals(1, s.launchCount);
    }

    @Test
    public void refusalsAreNamedInOrder() {
        in.fireAsked = true;
        in.holdFire = true;
        in.shovelClear = false;
        assertEquals(Refusal.HOLD_FIRE, f.why(in));
        in.holdFire = false;
        assertEquals(Refusal.SHOT_SHOVEL_OUT, f.why(in));
        in.shovelClear = true;
        in.gateOk = false;
        assertEquals(Refusal.GATE_FAULT, f.why(in));
        in.gateOk = true;
        in.permit = false;
        assertEquals(Refusal.FIRE_GATE, f.why(in));
        in.permit = true;
        in.ballStaged = false;
        assertEquals(Refusal.FIRE_GATE, f.why(in));
        in.ballStaged = true;
        assertEquals(Refusal.NONE, f.why(in));
    }

    @Test
    public void noFeedWithTheShovelOutOrWithoutThePermit() {
        in.fireAsked = true;
        in.shovelClear = false;
        step();
        assertEquals(SuperState.Fire.IDLE, f.state());
        assertEquals(Refusal.SHOT_SHOVEL_OUT, f.refusal());
        assertEquals(0.0, f.gate.power(), 0.0);
        in.shovelClear = true;
        in.permit = false;
        step();
        assertEquals(SuperState.Fire.IDLE, f.state());
        assertFalse(s.feedWindowOpen);
    }

    @Test
    public void aPresetShotNeedsAStillRobot() {
        in.fireAsked = true;
        in.presetShot = true;
        in.robotSpeedMps = 0.5;
        assertEquals(Refusal.FIRE_GATE, f.why(in));
        in.robotSpeedMps = 0.0;
        in.yawRateRadPerS = 1.0;
        assertEquals(Refusal.FIRE_GATE, f.why(in));
        in.yawRateRadPerS = 0.0;
        assertEquals(Refusal.NONE, f.why(in));
    }

    @Test
    public void recoverWaitsForTheWheelBandUntilItsTimeout() {
        feed();
        in.fireAsked = false;
        dip();
        in.s2Falling = true;
        step();
        int guard = 0;
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 500) {
            step();
        }
        assertEquals(SuperState.Fire.RECOVER, f.state());
        double start = t;
        in.wheelRadPerS = W * 0.5;
        while (f.state() == SuperState.Fire.RECOVER && t < start + 5.0) {
            step();
        }
        assertEquals(SuperState.Fire.IDLE, f.state());
        assertEquals(f.recoverTimeoutS, t - start, 2 * DT);
    }

    @Test
    public void theLastBallEndsInDone() {
        feed();
        in.fireAsked = false;
        in.held = 0;
        in.s2Falling = true;
        step();
        int guard = 0;
        while (f.state() != SuperState.Fire.DONE && guard++ < 1000) {
            step();
        }
        assertEquals(SuperState.Fire.DONE, f.state());
    }

    @Test
    public void aGateFaultAbortsTheShot() {
        feed();
        int guard = 0;
        while (f.state() != SuperState.Fire.ABORT && guard++ < 3000) {
            step();
        }
        assertEquals(SuperState.Fire.ABORT, f.state());
        assertTrue(s.gateFault);
        assertEquals(SuperState.Gate.FAULT, s.gate);
        in.fireAsked = true;
        step();
        assertEquals(Refusal.GATE_FAULT, f.why(in));
        assertFalse("a faulted gate is not shut: the pads stay clamped", f.escapement.open());
    }

    @Test
    public void abortHaltsTheGate() {
        feed();
        f.abort(t);
        assertEquals(SuperState.Fire.ABORT, f.state());
        assertEquals(0.0, f.gate.power(), 0.0);
        in.fireAsked = false;
        for (int k = 0; k < 100; k++) {
            step();
        }
        assertEquals(SuperState.Fire.IDLE, f.state());
    }

    @Test
    public void theEscapementClampsBeforeTheGateOpens() {
        assertTrue("open at rest", f.escapement.open());
        in.fireAsked = true;
        step();
        double clampAskedS = t;
        assertEquals(Escapement.State.CLAMPING, f.escapement.state());
        assertEquals("the gate waits for the clamp", GateCrank.State.IDLE, f.gate.state());
        assertEquals(0.0, f.gate.power(), 0.0);
        assertEquals(SuperState.Fire.IDLE, f.state());
        assertFalse(s.feedWindowOpen);
        int guard = 0;
        while (f.state() != SuperState.Fire.FEED_ONE && guard++ < 100) {
            assertEquals(GateCrank.State.IDLE, f.gate.state());
            step();
        }
        assertEquals(SuperState.Fire.FEED_ONE, f.state());
        assertEquals(GateCrank.State.TURNING, f.gate.state());
        assertTrue(f.escapement.clamped());
        assertTrue("the clamp held its settle time first", t - clampAskedS >= f.escapement.clampSettleS - 1e-9);
        assertEquals(f.escapement.clampedRad, f.escapement.commandRad(), 1e-12);
    }

    @Test
    public void theEscapementReleasesOnlyAfterTheGateShuts() {
        feed();
        in.fireAsked = false;
        in.s2Falling = true;
        double shutS = Double.NaN;
        int guard = 0;
        while (!f.escapement.open() && guard++ < 1000) {
            step();
            if (!f.gate.closed()) {
                assertFalse("never open while the gate is open", f.escapement.open());
                assertEquals(f.escapement.clampedRad, f.escapement.commandRad(), 1e-12);
            } else if (Double.isNaN(shutS)) {
                shutS = t;
            }
        }
        assertTrue(f.escapement.open());
        assertTrue(f.gate.closed());
        assertTrue("released after the gate shut", t - shutS >= f.escapement.releaseDelayS - 1e-9);
        assertEquals(f.escapement.openRad, f.escapement.commandRad(), 1e-12);
    }

    @Test
    public void aDroppedAskBeforeTheClampReleasesWithoutATurn() {
        in.fireAsked = true;
        step();
        in.fireAsked = false;
        for (int k = 0; k < 20; k++) {
            step();
        }
        assertTrue(f.escapement.open());
        assertEquals(GateCrank.State.IDLE, f.gate.state());
        assertEquals(GateCrank.State.IDLE, f.gate.state());
    }

    @Test
    public void aHaltedTurnKeepsThePadsClamped() {
        feed();
        step();
        f.abort(t);
        assertFalse("halted part way: the gate is not shut", f.gate.closed());
        in.fireAsked = false;
        for (int k = 0; k < 100; k++) {
            step();
            assertFalse(f.escapement.open());
        }
    }

    @Test
    public void theClampSettlesWhileTheFireGateIsClosedSoThePermitFeedsAtOnce() {
        in.permit = false;
        in.fireAsked = true;
        for (int k = 0; k < 20; k++) {
            step();
        }
        assertTrue("clamped while waiting for the permit", f.escapement.clamped());
        assertEquals(SuperState.Fire.IDLE, f.state());
        in.permit = true;
        step();
        assertEquals("no clamp wait once the permit passes", SuperState.Fire.FEED_ONE, f.state());
    }

    @Test
    public void holdFireNoBallAndTheShovelOutLeaveThePadsOpen() {
        in.fireAsked = true;
        in.holdFire = true;
        step();
        assertTrue(f.escapement.open());
        in.holdFire = false;
        in.ballStaged = false;
        step();
        assertTrue(f.escapement.open());
        in.ballStaged = true;
        in.shovelClear = false;
        step();
        assertTrue(f.escapement.open());
        assertEquals(GateCrank.State.IDLE, f.gate.state());
    }

    /** S2 unread from the turn's start until after the dip wait, a second ball on it then, and a dip too small to count. */
    @Test
    public void aSoftDipWithoutABeamReadingEndsTheOneTurn() {
        for (boolean known : new boolean[] {false, true}) {
            setUp();
            unreadTurn(known, 60, 0.8 * f.dipFracPollen);
            assertFalse(s.gateFault);
            assertEquals(GateCrank.State.IDLE, f.gate.state());
        }
    }

    /** The same without any dip: never a second turn, which would push out a ball nobody asked for. */
    @Test
    public void aTurnWithoutABeamReadingIsNeverRepeated() {
        for (int lost : new int[] {1, 40, 60, 1000}) {
            setUp();
            unreadTurn(true, lost, 0.0);
            assertEquals("lost for " + lost, lost == 1000, s.gateFault);
            setUp();
            unreadTurn(false, Math.max(40, lost), 0.0);
            assertTrue("nobody knows where the finger is", s.gateFault);
        }
    }

    /** One turn whose S2 reading is lost for the first {@code lost} loops; fails on a second turn. */
    private void unreadTurn(boolean phaseKnown, int lost, double dipFrac) {
        if (phaseKnown) {
            feed();
            in.fireAsked = false;
            in.s2Falling = true;
            for (int i = 0; i < 300; i++) {
                step();
            }
        }
        feed();
        in.fireAsked = false;
        double turned = 0.0;
        for (int i = 0; i < 1500; i++) {
            in.s2Read = i >= lost;
            in.ballStaged = in.s2Read;
            in.batteryV = 12.5;
            in.wheelRadPerS = i >= 20 && i < 34 ? W * (1.0 - dipFrac) : W;
            in.sampledRadPerS = in.wheelRadPerS;
            step();
            assertFalse(f.gate.state() == GateCrank.State.REVERSE && lost > 1);
            assertFalse(f.gate.state() == GateCrank.State.RETRY);
            turned += f.gate.power() * DT;
        }
        assertTrue("turned for " + turned, turned <= 1.2 * f.gate.nominalNectarS * f.gate.feedPower);
    }
}
