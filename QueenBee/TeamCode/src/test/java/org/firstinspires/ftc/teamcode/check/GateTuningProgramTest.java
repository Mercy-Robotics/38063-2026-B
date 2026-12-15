package org.firstinspires.ftc.teamcode.check;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

/**
 * QB Gate Tuning (M5-PLAN.md 1.1 SUPER row; BRINGUP-TUNING.md step 3): A one turn, Y a slow quarter, D-pad right a
 * timed run that measures the rate from S2 edges, left bumper a short reverse, D-pad up and down step the rate. Any
 * undeclared button stops everything (the one-button stop); every action ends in a bounded time.
 */
public class GateTuningProgramTest {
    private static final double DT = 0.02;
    private final GamepadInputs g = new GamepadInputs();
    private final GateTuningProgram p = new GateTuningProgram(2.0 * Math.PI * 2.0);
    private double t;

    private void press(int button) {
        g.buttons[0] = button;
        p.update(g, t += DT, false);
        g.buttons[0] = 0;
    }

    private void idle(boolean edge) {
        p.update(g, t += DT, edge);
    }

    @Test
    public void oneTurnRunsForOneTurnAtTheRateThenStops() {
        press(GamepadInputs.A);
        assertEquals(GateTuningProgram.Action.ONE_TURN, p.action());
        assertEquals(1.0, p.gatePower(), 0.0);
        int loops = 1;
        while (p.action() != GateTuningProgram.Action.IDLE && loops < 1000) {
            idle(false);
            loops++;
        }
        assertEquals("half a second at 2 turns/s", 0.5, loops * DT, 2 * DT);
        assertEquals(0.0, p.gatePower(), 0.0);
    }

    @Test
    public void anUndeclaredButtonStopsEverything() {
        press(GamepadInputs.A);
        assertEquals(1.0, p.gatePower(), 0.0);
        for (int b : new int[]{GamepadInputs.B, GamepadInputs.X, GamepadInputs.BACK, GamepadInputs.RIGHT_BUMPER}) {
            assertTrue(GateTuningProgram.stopKey(pad(b), GateTuningProgram.DECLARED));
        }
        g.buttons[1] = GamepadInputs.B;
        idle(false);
        g.buttons[1] = 0;
        assertEquals(GateTuningProgram.Action.STOPPED, p.action());
        assertEquals(0.0, p.gatePower(), 0.0);
        press(GamepadInputs.Y);
        assertEquals("stopped until A", GateTuningProgram.Action.STOPPED, p.action());
        press(GamepadInputs.A);
        assertEquals(GateTuningProgram.Action.IDLE, p.action());
    }

    private static GamepadInputs pad(int b) {
        GamepadInputs x = new GamepadInputs();
        x.buttons[0] = b;
        return x;
    }

    @Test
    public void theTimedRunMeasuresTheRateFromS2Edges() {
        press(GamepadInputs.DPAD_RIGHT);
        assertEquals(GateTuningProgram.Action.TIMED, p.action());
        assertTrue(p.indexerPower() > 0.0);
        // edges every 0.4 s: 2.5 turns/s
        double nextEdge = t + 0.4;
        int loops = 0;
        while (p.action() == GateTuningProgram.Action.TIMED && loops < 1000) {
            boolean edge = t + DT >= nextEdge - 1e-9;
            if (edge) {
                nextEdge += 0.4;
            }
            idle(edge);
            loops++;
        }
        assertEquals(GateTuningProgram.Action.IDLE, p.action());
        assertEquals(0.0, p.gatePower(), 0.0);
        assertEquals(2.5, p.measuredTurnsPerS(), 0.15);
        assertEquals(2.0 * Math.PI * p.measuredTurnsPerS(), p.rateRadPerS(), 1e-9);
    }

    @Test
    public void theTimedRunEndsWithoutEdges() {
        press(GamepadInputs.DPAD_RIGHT);
        int loops = 0;
        while (p.action() != GateTuningProgram.Action.IDLE && loops < 1000) {
            idle(false);
            loops++;
        }
        assertTrue(loops < 1000);
        assertTrue(Double.isNaN(p.measuredTurnsPerS()));
        assertEquals("the rate is kept", 2.0 * 2.0 * Math.PI, p.rateRadPerS(), 1e-9);
    }

    @Test
    public void theRateStepsAndNeverReachesZero() {
        press(GamepadInputs.DPAD_UP);
        assertEquals(2.0 + GateTuningProgram.RATE_STEP_TURNS, p.rateRadPerS() / (2.0 * Math.PI), 1e-9);
        for (int k = 0; k < 400; k++) {
            press(GamepadInputs.DPAD_DOWN);
            idle(false);
        }
        assertEquals(GateTuningProgram.RATE_STEP_TURNS, p.rateRadPerS() / (2.0 * Math.PI), 1e-9);
    }

    @Test
    public void theReverseIsShort() {
        press(GamepadInputs.LEFT_BUMPER);
        assertEquals(GateTuningProgram.REVERSE_POWER, p.indexerPower(), 0.0);
        assertEquals(0.0, p.gatePower(), 0.0);
        for (int k = 0; k < (int) Math.ceil(GateTuningProgram.REVERSE_S / DT) + 1; k++) {
            idle(false);
        }
        assertEquals(GateTuningProgram.Action.IDLE, p.action());
        assertFalse(p.indexerPower() != 0.0);
    }
}
