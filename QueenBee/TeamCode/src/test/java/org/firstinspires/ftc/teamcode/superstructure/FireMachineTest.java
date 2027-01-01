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
        in.fireAsked = false;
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
        // the crank turns while the pads close; the finger must not clear the ball before they hold
        int guard = 0;
        while (!f.escapement.clamped() && guard++ < 100) {
            assertTrue("the finger still blocks the ball", f.gate.phase() < f.gate.fingerClearPhase);
            step();
        }
        assertTrue(f.gate.phase() < f.gate.fingerClearPhase);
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
        in.permit = false; // the pads may clamp, but no turn starts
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

    /** Four balls: each next one is staged as the gate shuts, and the wheel dips 4% and is back 0.1 s later. */
    @Test
    public void aVolleyIsABurst() {
        in.fireAsked = true;
        in.held = 4;
        double[] firedS = new double[4];
        int n = 0;
        double releaseS = Double.NaN;
        for (int k = 0; k < 2000 && n < 4; k++) {
            if (f.gate.state() == GateCrank.State.TURNING && f.gate.phase() >= f.gate.releasePhase
                    && Double.isNaN(releaseS)) {
                in.s2Falling = true;
                in.ballStaged = false;
                releaseS = t;
            }
            in.wheelRadPerS = t - releaseS < 0.1 ? 0.95 * W : W;
            if (f.escapement.open()) {
                in.ballStaged = true;
                releaseS = Double.NaN;
            }
            step();
            if (f.fired()) {
                firedS[n++] = t;
            }
        }
        assertEquals(4, n);
        double turnS = 1.0 / f.gate.rateTurnsPerS;
        assertTrue("4 balls in " + (firedS[3] - firedS[0]), firedS[3] - firedS[0] <= 3.0 * (turnS + 0.10));
    }

    /** The throw that falls back passes S2 too: with the lift up only the wheel dip is a shot. */
    @Test
    public void aRaisedThrowThatFallsBackIsNoShot() {
        in.raised = true;
        feed();
        in.fireAsked = false;
        in.s2Falling = true;
        int guard = 0;
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 500) {
            step();
        }
        assertEquals(SuperState.Fire.RECOVER, f.state());
        assertEquals(0, s.launchCount);

        while (f.state() != SuperState.Fire.IDLE && guard++ < 1000) {
            step();
        }
        feed();
        in.fireAsked = false;
        in.s2Falling = true;
        for (int i = 0; i < 12; i++) {
            step(); // the climb
        }
        assertEquals("not before the wheel feels it", 0, s.launchCount);
        dip();
        while (f.state() == SuperState.Fire.FEED_ONE && guard++ < 1500) {
            step();
            if (f.fired()) {
                assertTrue(f.dipShot());
                assertFalse("S2 saw its edge: it is not at fault", f.dipWithoutEdge());
            }
        }
        assertEquals(1, s.launchCount);
    }

    /** A POLLEN slows the wheel by about 3% in 1% of noise: no two samples in a row are 4% down. */
    @Test
    public void aSmallDipInTheNoiseIsStillARaisedShot() {
        for (int ball = 0; ball < 2; ball++) { // one that reaches the wheels, and one that does not
            setUp();
            in.raised = true;
            double[] noise = {0.01, -0.012, 0.004, -0.006, 0.012, -0.008};
            feed();
            in.fireAsked = false;
            for (int i = 0; f.state() == SuperState.Fire.FEED_ONE && i < 500; i++) {
                in.s2Falling = i == 8;
                in.wheelRadPerS = W * (1.0 + noise[i % 6] - (ball == 0 && i > 18 ? 0.025 : 0.0));
                step();
            }
            assertEquals(ball == 0 ? 1 : 0, s.launchCount);
        }
    }
}
