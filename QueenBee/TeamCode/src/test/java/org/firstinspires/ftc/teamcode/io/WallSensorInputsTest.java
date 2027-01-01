package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class WallSensorInputsTest {
    private static final int F = WallSensorInputs.FRONT;

    @Test
    public void anOldFrontReadingIsDistanceUnknown() {
        WallSensorInputs in = new WallSensorInputs();
        in.connected[F] = true;
        in.raw[F] = 200.0;
        in.sampleNs[F] = 5_000_000_000L;
        long limit = in.sampleNs[F] + (long) (WallSensorInputs.FRONT_MAX_AGE_S * 1e9);
        in.fresh[F] = false; // between polls it still counts
        assertEquals(0.2, in.frontM(limit), 1e-9);
        assertFalse(in.frontOld(limit));
        assertTrue(Double.isNaN(in.frontM(limit + 1)));
        assertTrue(in.frontOld(limit + 1));
        in.timedOut[F] = true;
        assertTrue(Double.isNaN(in.frontM(limit)));
        in.timedOut[F] = false;
        in.connected[F] = false;
        assertTrue(Double.isNaN(in.frontM(limit)));
    }
}
