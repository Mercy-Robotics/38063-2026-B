package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 {@code SdFullTest}: a failing write (a full SD card) turns the log off with exactly one alert; the
 * loop is unaffected (it keeps running, recording returns at once, nothing throws).
 */
public class SdFullTest {
    @Test
    public void aFailingWriteTurnsTheLogOffWithOneAlertAndTheLoopRunsOn() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        SplittableRandom rng = new SplittableRandom(5);
        for (int i = 0; i < 50; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
        assertFalse(m.log.isOff());
        m.failWrites = true; // the card is full from here on
        long eventsBefore = m.alerts.eventTotal();
        long t0 = System.nanoTime();
        for (int i = 50; i < 2050; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
        double perLoopMs = (System.nanoTime() - t0) / 1e6 / 2000;
        assertTrue(m.writer.failed());
        assertTrue(m.log.isOff());
        int off = m.alerts.find(InputLog.ALERT_LOG_OFF);
        assertTrue("LOG_OFF raised", m.alerts.isActive(off));
        assertTrue("the alert says why: " + m.alerts.detail(off), m.alerts.detail(off).contains("ENOSPC"));
        assertEquals("exactly one alert event", 1, m.alerts.eventTotal() - eventsBefore);
        assertTrue("the loop is unaffected: " + perLoopMs + " ms per loop", perLoopMs < 1.0);
        m.finish(); // stop after a failure never throws
    }
}
