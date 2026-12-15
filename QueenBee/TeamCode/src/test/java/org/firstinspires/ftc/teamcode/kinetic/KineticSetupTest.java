package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.junit.After;
import org.junit.Test;

/**
 * M1-PLAN.md section 4 {@code KineticSetupTest} (M1 part), G15; KINETIC-PLAN.md 5: the tunable listener only bumps
 * {@link TuningShadow}'s counter, and the per-OpMode clock pair sets Kinetic's command clock to the robot's loop clock
 * and clears it at stop. Uses only {@code com.kinetic.auto.KineticCommands} (pure Java), never Kinetic's server.
 * Pin de5542d: the test settings reach {@code Kinetic.tuning} (KINETIC-PLAN.md 0.6; the server is not started).
 */
public class KineticSetupTest {
    /** A clock the test sets by hand. */
    private static final class HandClock implements Clock {
        long ns;

        @Override
        public long nowNs() {
            return ns;
        }
    }

    @After
    public void restore() {
        KineticCommands.setClock(null);
        // Kinetic.tuning is process-wide and the test JVM is shared: put hold-to-run back to Kinetic's default. The
        // output cap stays set (the public API cannot clear it); it equals the production value KineticSetup sets.
        Kinetic.tuning.requireHold(false);
    }

    @Test
    public void theListenerOnlyBumpsTheCounter() {
        int before = TuningShadow.changeCount();
        KineticSetup.LISTENER.onTunableChanged("Driving.TRIGGER_THRESHOLD", 0.3);
        KineticSetup.LISTENER.onTunableChanged("Driving.TRIGGER_THRESHOLD", 0.4);
        assertEquals(before + 2, TuningShadow.changeCount());
    }

    @Test
    public void forOpModeSetsTheLoopClock() {
        HandClock c = new HandClock();
        c.ns = 42_000_000_000L;
        KineticSetup.forOpMode(c);
        assertEquals(42.0, KineticCommands.nowS(), 1e-9);
        c.ns += 1_500_000_000L;
        assertEquals(43.5, KineticCommands.nowS(), 1e-9);
    }

    @Test
    public void afterOpModeClearsTheClock() {
        HandClock c = new HandClock();
        c.ns = 7L; // far from System.nanoTime()
        KineticSetup.forOpMode(c);
        KineticSetup.afterOpMode();
        double system = System.nanoTime() * 1e-9;
        assertTrue("back on System.nanoTime()", Math.abs(KineticCommands.nowS() - system) < 5.0);
    }

    @Test
    public void aNullClockMeansKineticsDefault() {
        assertNull(KineticSetup.clockOf(null));
        KineticSetup.forOpMode(null);
        assertTrue(Math.abs(KineticCommands.nowS() - System.nanoTime() * 1e-9) < 5.0);
    }

    @Test
    public void theClockIsSeconds() {
        HandClock c = new HandClock();
        c.ns = 2_500_000_000L;
        KineticClock k = KineticSetup.clockOf(c);
        assertEquals(2.5, k.nowS(), 1e-12);
    }

    @Test
    public void thePortPassesTheClockThrough() {
        HandClock c = new HandClock();
        c.ns = 9_000_000_000L;
        KineticPortLive port = new KineticPortLive();
        port.forOpMode(c);
        assertEquals(9.0, KineticCommands.nowS(), 1e-9);
        port.afterOpMode();
        assertTrue(Math.abs(KineticCommands.nowS() - 9.0) > 1.0 || System.nanoTime() * 1e-9 < 10.0);
    }

    @Test
    public void theTestSettingsReachKinetic() {
        KineticSetup.testSettings();
        assertEquals(QbTuning.KineticTests.MAX_POWER, Kinetic.tuning.maxPower(), 1e-12);
        assertEquals(QbTuning.KineticTests.REQUIRE_HOLD, Kinetic.tuning.requireHold());
        assertTrue("the INIT line names Queen Bee's cap, not Kinetic's default: " + Kinetic.tuning.outputCapLine(),
                !Kinetic.tuning.outputCapLine().contains("Kinetic default"));
    }
}
