package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The driver override (AUTONOMY.md 9): a hard push hands the drive over in the same update (one loop), a lighter push
 * held for the hold time does too, a shorter nudge does not; idle sticks (noise under {@link DriverOverride#IDLE_STICK}
 * included) for the resume time hand it back; a non-finite stick counts as idle. The sim-level check (the drive source
 * in the loop of the push) is {@code AutonomousTeleOpSimTest.hardPushHandsTheDriveOverInOneLoop}.
 */
public class DriverOverrideTest {
    static final double DT = 0.02;
    static final double HARD = 0.6;
    static final double HOLD_S = 0.15;
    static final double RESUME_S = 1.0;

    private static boolean step(DriverOverride o, double stick) {
        return o.update(stick, DT, HARD, HOLD_S, RESUME_S);
    }

    @Test
    public void aHardPushTakesTheDriveInTheSameLoop() {
        DriverOverride o = new DriverOverride();
        assertFalse(step(o, 0.0));
        assertTrue("the first loop of a hard push", step(o, HARD));
        assertTrue(o.driverHasDrive());
        assertEquals(1L, o.takeovers());
    }

    @Test
    public void aSteadyNudgeTakesItAfterTheHoldTime() {
        DriverOverride o = new DriverOverride();
        int loops = 0;
        while (!step(o, 0.3)) {
            loops++;
            assertTrue("took too long", loops < 100);
        }
        assertEquals((int) Math.ceil(HOLD_S / DT) - 1, loops, 1);
    }

    @Test
    public void aShortNudgeDoesNot() {
        DriverOverride o = new DriverOverride();
        for (int i = 0; i < (int) (HOLD_S / DT) - 2; i++) {
            assertFalse(step(o, 0.3));
        }
        assertFalse(step(o, 0.0));
        assertFalse(o.driverHasDrive());
    }

    @Test
    public void idleSticksHandItBack() {
        DriverOverride o = new DriverOverride();
        step(o, 0.9);
        double t = 0.0;
        while (step(o, DriverOverride.IDLE_STICK * 0.5)) {
            t += DT;
            assertTrue("never handed back", t < 5.0);
        }
        assertEquals(RESUME_S, t + DT, DT + 1e-9);
        // a push during the idle time restarts it
        step(o, 0.9);
        for (int i = 0; i < (int) (0.8 * RESUME_S / DT); i++) {
            step(o, 0.0);
        }
        step(o, 0.2);
        for (int i = 0; i < (int) (0.8 * RESUME_S / DT); i++) {
            assertTrue(step(o, 0.0));
        }
    }

    @Test
    public void aNonFiniteStickCountsAsIdle() {
        DriverOverride o = new DriverOverride();
        assertFalse(step(o, Double.NaN));
        step(o, 0.9);
        for (int i = 0; i < (int) (RESUME_S / DT) + 2; i++) {
            step(o, Double.NaN);
        }
        assertFalse(o.driverHasDrive());
    }

    @Test
    public void resetGivesTheDriveBack() {
        DriverOverride o = new DriverOverride();
        step(o, 0.9);
        o.reset();
        assertFalse(o.driverHasDrive());
        assertEquals(0.0, o.idleS(), 0.0);
    }
}
