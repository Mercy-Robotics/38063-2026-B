package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** LOCALIZATION.md 8.3 and 16: the 128-slot odometry ring (interpolation, heading wrap, overwrite, window maxima). */
public class OdomHistoryTest {
    private static final long MS = 1_000_000L;

    @Test
    public void interpolatesAndWrapsTheHeading() {
        OdomHistory h = new OdomHistory();
        h.push(0, 0.0, 0.0, Math.PI - 0.1);
        h.push(10 * MS, 0.1, 0.2, -Math.PI + 0.1); // crossed the wrap: +0.2 rad
        double[] o = new double[3];
        assertTrue(h.sample(5 * MS, o));
        assertEquals(0.05, o[0], 1e-12);
        assertEquals(0.1, o[1], 1e-12);
        assertEquals(Math.PI, Math.abs(o[2]), 1e-9);
        assertEquals(0.2 / 0.010, h.turnRateAtRadPerS(5 * MS), 1e-6);
        assertEquals(Math.sqrt(0.05) / 0.010, h.speedAtMps(5 * MS), 1e-6);
    }

    @Test
    public void outsideTheWindowIsFalseAndTheRingOverwrites() {
        OdomHistory h = new OdomHistory();
        double[] o = new double[3];
        assertFalse(h.sample(0, o));
        for (int i = 0; i < 200; i++) {
            h.push(i * 10 * MS, i, 0, 0);
        }
        assertEquals(OdomHistory.CAPACITY, h.size());
        assertEquals(199 * 10 * MS, h.newestNs());
        assertEquals((200 - OdomHistory.CAPACITY) * 10 * MS, h.oldestNs());
        assertFalse(h.sample(h.oldestNs() - 1, o));
        assertFalse(h.sample(h.newestNs() + 1, o));
        assertTrue(h.sample(h.newestNs(), o));
        assertEquals(199.0, o[0], 1e-12);
    }

    @Test
    public void windowMaximaFindASpikeBetweenSamples() {
        OdomHistory h = new OdomHistory();
        double th = 0;
        for (int i = 0; i <= 20; i++) {
            th += i == 10 ? 0.05 : 0.001; // one 5 rad/s segment ending at 100 ms
            h.push(i * 10 * MS, 0.01 * i, 0, th);
        }
        assertEquals(5.0, h.maxTurnRateRadPerS(50 * MS, 150 * MS), 1e-9);
        assertEquals(0.1, h.maxTurnRateRadPerS(120 * MS, 200 * MS), 1e-9);
        assertEquals(1.0, h.maxSpeedMps(0, 200 * MS), 1e-9);
    }
}
