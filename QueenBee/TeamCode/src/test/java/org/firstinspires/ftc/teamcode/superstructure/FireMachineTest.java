package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Before;
import org.junit.Test;

/**
 * FireMachine (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 6.4, 10.2): one gate turn per ball, counted by the S2 edge
 * and confirmed by the wheel dip, fed only on RobotState.fire's permit, never with the shovel out of STOW and GATE;
 * publishes the feed window and the fired event. Moves the IndexerLogicTest shot cases (dip confirm, late dip, edge
 * without dip).
 */
public class FireMachineTest {
    private static final double DT = 0.01;
    private static final double W = 300.0;

    private FireMachine f;
    private SuperState s;
    private FireMachine.In in;
    private double t;

    @Before
    public void setUp() {
        f = new FireMachine(new GateCrank());
        f.gate.rephase();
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

    private void dip() {
        in.wheelRadPerS = W * (1.0 - 2.0 * f.dipFracPollen);
        step();
        step();
        in.wheelRadPerS = W;
    }

    @Test
    public void aNormalShotIsCountedByS2AndConfirmedByTheDip() {
        in.fireAsked = true;
        step();
        assertEquals(SuperState.Fire.FEED_ONE, f.state());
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
        in.fireAsked = true;
        step();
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
        in.fireAsked = true;
        step();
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
        in.fireAsked = true;
        step();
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
        in.fireAsked = true;
        step();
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
        in.fireAsked = true;
        step();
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
        in.fireAsked = true;
        step();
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
    }

    @Test
    public void abortHaltsTheGate() {
        in.fireAsked = true;
        step();
        f.abort(t);
        assertEquals(SuperState.Fire.ABORT, f.state());
        assertEquals(0.0, f.gate.power(), 0.0);
        in.fireAsked = false;
        for (int k = 0; k < 100; k++) {
            step();
        }
        assertEquals(SuperState.Fire.IDLE, f.state());
    }
}
