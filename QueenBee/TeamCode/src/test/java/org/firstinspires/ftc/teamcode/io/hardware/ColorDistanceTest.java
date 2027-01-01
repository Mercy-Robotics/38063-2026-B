package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ColorDistanceTest {
    @Test
    public void theDistanceIsTheSdkCurve() {
        assertEquals(6.0 * 25.4, SdkDev.ColorImpl.mmOfRaw(0), 1e-9);
        assertEquals(6.0 * 25.4, SdkDev.ColorImpl.mmOfRaw(1), 1e-9);
        assertEquals(25.4 * Math.pow((2047 - 26.98) / 325.961, -0.75934), SdkDev.ColorImpl.mmOfRaw(2047), 1e-9);
    }

    @Test
    public void aRestartedChipIsSetUpAgainOnceASecondUntilItHolds() {
        boolean[] works = {true};
        int[] tries = {0};
        SdkDev.ColorImpl.Setup s = new SdkDev.ColorImpl.Setup(() -> {
            tries[0]++;
            return works[0];
        }, 0L);
        assertTrue(s.done);
        works[0] = false;
        s.update(true, 5_000_000_000L);
        assertFalse("the setup after the restart failed", s.done);
        s.update(false, 5_900_000_000L);
        assertEquals("not every loop", 2, tries[0]);
        works[0] = true;
        s.update(false, 6_000_000_000L);
        assertTrue(s.done);
        s.update(false, 9_000_000_000L);
        assertEquals("no more once it holds", 3, tries[0]);
    }

    @Test
    public void oneBlockHoldsTheStatusTheProximityAndTheColors() {
        double[] out = new double[5];
        byte[] b = new byte[SdkDev.ColorImpl.BLOCK];
        b[0] = (byte) 0xC2; // the part ID
        b[2] = (byte) 0xFF;
        b[3] = 0x0F; // 2047 and the overflow bit
        b[7] = 100; // green
        b[10] = 100; // blue
        b[13] = (byte) 200; // red
        SdkDev.ColorImpl.decode(b, out);
        assertEquals(214, out[0], 0.0);
        assertEquals(100, out[1], 0.0);
        assertEquals(155, out[2], 0.0);
        assertEquals((214 + 100 + 155) / 3, out[3], 0.0);
        assertEquals(SdkDev.ColorImpl.mmOfRaw(2047), out[4], 0.0);
        byte[] zeros = new byte[SdkDev.ColorImpl.BLOCK];
        SdkDev.ColorImpl.decode(zeros, out);
        assertFalse(SdkDev.ColorImpl.good(zeros));
        assertTrue("a failed read", Double.isNaN(out[4]));
        zeros[0] = (byte) 0xC2;
        SdkDev.ColorImpl.decode(zeros, out);
        assertTrue(SdkDev.ColorImpl.good(zeros));
        assertEquals("nothing near", 6.0 * 25.4, out[4], 1e-9);
    }
}
