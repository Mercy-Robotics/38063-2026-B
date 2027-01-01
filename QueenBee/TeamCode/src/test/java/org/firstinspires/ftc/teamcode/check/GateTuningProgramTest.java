package org.firstinspires.ftc.teamcode.check;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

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
        // Edges every 0.4 s: 2.5 turns/s.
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
    public void theIndexerRunsThreeSecondsAtMost() {
        for (int i = 0; i < 200; i++) {
            press(GamepadInputs.DPAD_DOWN); // the slowest rate
            idle(false);
        }
        press(GamepadInputs.DPAD_RIGHT);
        double from = t;
        while (p.indexerPower() > 0.0) {
            idle(false);
        }
        assertEquals(3.0, t - from, 2 * DT);
    }

    @Test
    public void threeReversesThenATwoSecondPause() {
        for (int i = 0; i < 4; i++) {
            press(GamepadInputs.LEFT_BUMPER);
            assertEquals("press " + (i + 1), i < 3, p.indexerPower() < 0.0);
            for (int k = 0; k < 12; k++) {
                idle(false);
            }
        }
        for (int k = 0; k < 90; k++) {
            idle(false);
        }
        press(GamepadInputs.LEFT_BUMPER);
        assertTrue(p.indexerPower() < 0.0);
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
