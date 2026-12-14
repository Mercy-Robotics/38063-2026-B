package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * TEST-PLAN.md 4.3: an exception in each of the 17 steps is caught, drops only that step's subsystem to its safe action,
 * logs once, and raises one alert; a drive exception switches to sticks-only for the rest of the OpMode. The Robot-level
 * half (the safe action applied, SticksDrive taking over) is in {@code RobotLoopTest}.
 */
public class PhaseGuardTest {
    private static final Runnable THROWS = new Runnable() {
        @Override
        public void run() {
            throw new IllegalStateException("boom");
        }
    };
    private static final Runnable FINE = new Runnable() {
        @Override
        public void run() {
        }
    };

    @Test
    public void fatalVmErrorsAreNotSwallowed() {
        // Review R15: out of memory and stack overflow end the OpMode; they are not a step fault.
        PhaseGuard g = new PhaseGuard(new Alerts());
        g.beginLoop();
        try {
            g.run(LoopSection.DRIVE, () -> {
                throw new StackOverflowError("deep");
            });
            org.junit.Assert.fail("a VirtualMachineError is rethrown");
        } catch (StackOverflowError expected) {
            assertEquals(0, g.faults(LoopSection.DRIVE));
        }
    }

    /** Stands in for the SDK's {@code OpModeManagerImpl.ForceStopException} (matched by simple name). */
    static final class ForceStopException extends RuntimeException {
    }

    @Test
    public void theSdkForceStopIsNotSwallowed() {
        PhaseGuard g = new PhaseGuard(new Alerts());
        g.beginLoop();
        try {
            g.run(LoopSection.READ, () -> {
                throw new ForceStopException();
            });
            org.junit.Assert.fail("the OpMode's forced stop is rethrown");
        } catch (ForceStopException expected) {
            assertEquals(0, g.faults(LoopSection.READ));
        }
    }

    @Test
    public void everyStepIsCaughtLogsOnceAndRaisesOneAlert() {
        for (LoopSection s : LoopSection.values()) {
            Alerts alerts = new Alerts();
            PhaseGuard g = new PhaseGuard(alerts);
            long eventsBefore = alerts.eventTotal();
            for (int loop = 0; loop < 3; loop++) {
                g.beginLoop();
                for (LoopSection other : LoopSection.values()) {
                    boolean ok = g.run(other, other == s ? THROWS : FINE);
                    assertEquals(s + " in " + other, other != s, ok);
                }
            }
            assertEquals(s.name(), 3, g.faults(s));
            assertEquals(s + ": one log line for three faults", 1, alerts.eventTotal() - eventsBefore);
            assertTrue(alerts.isActive(g.alertId(s)));
            assertEquals(1, alerts.activeCount());
            assertEquals("PHASE_" + s.name(), alerts.name(g.alertId(s)));
            assertTrue(alerts.detail(g.alertId(s)).contains("boom"));
            assertEquals(s, g.lastFault());
            for (LoopSection other : LoopSection.values()) {
                if (other != s) {
                    assertEquals(0, g.faults(other));
                }
            }
            assertEquals(s == LoopSection.DRIVE, g.sticksOnly());
        }
    }

    @Test
    public void everyStepHasTheDesignedSafeAction() {
        assertEquals(PhaseGuard.SafeAction.ZERO_DT, PhaseGuard.safeFor(LoopSection.CLOCK));
        assertEquals(PhaseGuard.SafeAction.SAFE_ALL, PhaseGuard.safeFor(LoopSection.BULK_CLEAR));
        assertEquals(PhaseGuard.SafeAction.SAFE_ALL, PhaseGuard.safeFor(LoopSection.READ));
        assertEquals(PhaseGuard.SafeAction.LOGGING_OFF, PhaseGuard.safeFor(LoopSection.RECORD_INPUTS));
        assertEquals(PhaseGuard.SafeAction.POSE_HOLD, PhaseGuard.safeFor(LoopSection.FUSION));
        assertEquals(PhaseGuard.SafeAction.SAFE_MECHANISMS, PhaseGuard.safeFor(LoopSection.GAME_MODEL));
        assertEquals(PhaseGuard.SafeAction.SAFE_ALL, PhaseGuard.safeFor(LoopSection.INTENT));
        assertEquals(PhaseGuard.SafeAction.SAFE_MECHANISMS, PhaseGuard.safeFor(LoopSection.SHOT));
        assertEquals(PhaseGuard.SafeAction.SAFE_MECHANISMS, PhaseGuard.safeFor(LoopSection.SUPERSTRUCTURE));
        assertEquals(PhaseGuard.SafeAction.STICKS_ONLY, PhaseGuard.safeFor(LoopSection.DRIVE));
        assertEquals(PhaseGuard.SafeAction.SAFE_MECHANISMS, PhaseGuard.safeFor(LoopSection.MECHANISMS));
        assertEquals(PhaseGuard.SafeAction.SAFE_MECHANISMS, PhaseGuard.safeFor(LoopSection.WORKER_POST));
        assertEquals(PhaseGuard.SafeAction.SKIP_WRITES, PhaseGuard.safeFor(LoopSection.WRITE));
        assertEquals(PhaseGuard.SafeAction.LOGGING_OFF, PhaseGuard.safeFor(LoopSection.RECORD_OUTPUTS));
        assertEquals(PhaseGuard.SafeAction.PUBLISH_OFF, PhaseGuard.safeFor(LoopSection.PUBLISH));
        assertEquals(PhaseGuard.SafeAction.KINETIC_OFF, PhaseGuard.safeFor(LoopSection.KINETIC_LOOP));
        assertEquals(PhaseGuard.SafeAction.TIMER_OFF, PhaseGuard.safeFor(LoopSection.LOOP_TIMER));
    }

    @Test
    public void sticksOnlyLastsTheOpModeAndResetsAtTheNext() {
        PhaseGuard g = new PhaseGuard(new Alerts());
        g.run(LoopSection.DRIVE, THROWS);
        for (int i = 0; i < 10; i++) {
            g.beginLoop();
            g.run(LoopSection.DRIVE, FINE);
            assertTrue(g.sticksOnly());
        }
        g.resetOpMode();
        assertFalse(g.sticksOnly());
        assertEquals(0, g.faults(LoopSection.DRIVE));
    }

    @Test
    public void recordsTheOrderAndTheCurrentStep() {
        final PhaseGuard g = new PhaseGuard(new Alerts());
        final LoopSection[] seen = new LoopSection[1];
        g.beginLoop();
        g.run(LoopSection.CLOCK, FINE);
        g.run(LoopSection.READ, new Runnable() {
            @Override
            public void run() {
                seen[0] = g.current();
            }
        });
        assertEquals(LoopSection.READ, seen[0]);
        assertNull(g.current());
        assertEquals(2, g.orderCount());
        assertEquals(LoopSection.CLOCK, g.orderAt(0));
        assertEquals(LoopSection.READ, g.orderAt(1));
        assertNotNull(g.orderAt(1));
    }
}
