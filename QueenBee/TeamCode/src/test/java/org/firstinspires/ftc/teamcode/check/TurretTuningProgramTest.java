package org.firstinspires.ftc.teamcode.check;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

/**
 * QB Turret Tuning (M5-PLAN.md 1.1 SUPER row; BRINGUP-TUNING.md step 6): D-pad right and left queue a 30 deg step, Y
 * queues the -170 to +170 sweep, A starts what is queued; nothing moves without a zero; inside the soft limits; every
 * move times out; the one-button stop.
 */
public class TurretTuningProgramTest {
    private static final double DT = 0.02;
    private final GamepadInputs g = new GamepadInputs();
    private final TurretTuningProgram p = new TurretTuningProgram();
    private double t;
    private double angle;

    private void press(int b) {
        g.buttons[0] = b;
        p.update(g, angle, t += DT);
        g.buttons[0] = 0;
    }

    /** A turret that moves at 200 deg/s toward the target. */
    private void run(int loops) {
        for (int k = 0; k < loops; k++) {
            if (p.active()) {
                double d = p.targetDeg() - angle;
                angle += Math.max(-4.0, Math.min(4.0, d));
            }
            p.update(g, angle, t += DT);
        }
    }

    @Test
    public void aStepIsQueuedThenStartedByA() {
        press(GamepadInputs.DPAD_RIGHT);
        assertEquals(TurretTuningProgram.Phase.QUEUED, p.phase());
        assertEquals(30.0, p.queuedDeg(), 0.0);
        assertFalse("nothing moves until A", p.active());
        press(GamepadInputs.A);
        assertEquals(TurretTuningProgram.Phase.MOVING, p.phase());
        run(50);
        assertEquals(TurretTuningProgram.Phase.IDLE, p.phase());
        assertEquals(30.0, angle, TurretTuningProgram.ARRIVE_DEG);
    }

    @Test
    public void theSweepGoesLowThenHigh() {
        press(GamepadInputs.Y);
        press(GamepadInputs.A);
        assertEquals(TurretTuningProgram.Phase.SWEEP_LOW, p.phase());
        run(100);
        assertEquals(TurretTuningProgram.Phase.SWEEP_HIGH, p.phase());
        run(200);
        assertEquals(TurretTuningProgram.Phase.IDLE, p.phase());
        assertEquals(TurretTuningProgram.SWEEP_HIGH_DEG, angle, TurretTuningProgram.ARRIVE_DEG);
    }

    @Test
    public void stepsStayInsideTheSoftLimits() {
        angle = 180.0;
        press(GamepadInputs.DPAD_RIGHT);
        assertEquals(TurretTuningProgram.SOFT_LIMIT_DEG, p.queuedDeg(), 0.0);
        angle = -175.0;
        press(GamepadInputs.DPAD_LEFT);
        assertEquals(-TurretTuningProgram.SOFT_LIMIT_DEG, p.queuedDeg(), 0.0);
    }

    @Test
    public void noZeroMeansNoMotion() {
        press(GamepadInputs.DPAD_RIGHT);
        press(GamepadInputs.A);
        assertTrue(p.active());
        p.update(g, Double.NaN, t += DT);
        assertFalse(p.active());
        assertEquals(TurretTuningProgram.Phase.IDLE, p.phase());
    }

    @Test
    public void aStuckTurretTimesOut() {
        press(GamepadInputs.DPAD_RIGHT);
        press(GamepadInputs.A);
        double limit = 30.0 / TurretTuningProgram.MIN_SPEED_DEG_PER_S + TurretTuningProgram.TIMEOUT_MARGIN_S;
        for (int k = 0; k < (int) Math.ceil(limit / DT) + 2; k++) {
            p.update(g, angle, t += DT);
        }
        assertEquals(TurretTuningProgram.Phase.TIMED_OUT, p.phase());
        assertFalse(p.active());
        press(GamepadInputs.A);
        assertEquals(TurretTuningProgram.Phase.IDLE, p.phase());
    }

    @Test
    public void anUndeclaredButtonStops() {
        press(GamepadInputs.DPAD_RIGHT);
        press(GamepadInputs.A);
        g.buttons[1] = GamepadInputs.X;
        p.update(g, angle, t += DT);
        g.buttons[1] = 0;
        assertEquals(TurretTuningProgram.Phase.STOPPED, p.phase());
        assertFalse(p.active());
        assertTrue(p.powerClamp() <= 1.0);
    }
}
