package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.junit.Test;

/** A full SD card turns the log off with exactly one alert, and the loop runs on. */
public class SdFullTest {
    @Test
    public void aFailingWriteTurnsTheLogOffWithOneAlertAndTheLoopRunsOn() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        SplittableRandom rng = new SplittableRandom(5);
        InRunCapTest.loops(m, 0, 50, rng);
        assertFalse(m.log.isOff());
        m.failWrites = true; // the card is full from here on
        long eventsBefore = m.alerts.eventTotal();
        long t0 = System.nanoTime();
        InRunCapTest.loops(m, 50, 2050, rng);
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
