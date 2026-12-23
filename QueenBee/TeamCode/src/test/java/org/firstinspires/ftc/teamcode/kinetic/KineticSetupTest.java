package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticCommands;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.junit.After;
import org.junit.Test;

public class KineticSetupTest {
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
        // Kinetic.tuning is process-wide and the test JVM is shared. The output cap stays set (the public API cannot
        // clear it), but it equals the production value.
        Kinetic.tuning.requireHold(false);
    }

    @Test
    public void theListenerOnlyBumpsTheCounter() {
        int before = TuningShadow.changeCount();
        KineticSetup.LISTENER.onTunableChanged("TeleOp.STICK_DEADBAND", 0.3);
        KineticSetup.LISTENER.onTunableChanged("TeleOp.STICK_DEADBAND", 0.4);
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
