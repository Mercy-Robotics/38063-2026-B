package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ColorDistanceTest {
    @Test
    public void rawZeroIsAFailedReadAndTheRestIsTheSdkCurve() {
        assertTrue(Double.isNaN(SdkDev.ColorImpl.mmOfRaw(0)));
        assertEquals(6.0 * 25.4, SdkDev.ColorImpl.mmOfRaw(1), 1e-9);
        assertEquals(25.4 * Math.pow((2047 - 26.98) / 325.961, -0.75934), SdkDev.ColorImpl.mmOfRaw(2047), 1e-9);
    }
}
