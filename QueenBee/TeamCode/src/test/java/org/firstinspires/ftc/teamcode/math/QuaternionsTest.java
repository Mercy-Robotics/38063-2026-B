package org.firstinspires.ftc.teamcode.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@link Quaternions#yawPitchRoll}: the IMU's yaw, pitch, and roll from its one quaternion sample (review finding 8, R7).
 * Single-axis rotations give back their angle; the full convention is checked on the hub in FL-01.
 */
public class QuaternionsTest {
    private final double[] out = new double[3];

    @Test
    public void identityIsZero() {
        Quaternions.yawPitchRoll(1, 0, 0, 0, out);
        assertEquals(0.0, out[0], 1e-12);
        assertEquals(0.0, out[1], 1e-12);
        assertEquals(0.0, out[2], 1e-12);
    }

    @Test
    public void singleAxisRotationsGiveTheirAngle() {
        for (double a : new double[] {-3.0, -1.2, 0.4, 2.9}) {
            Quaternions.yawPitchRoll(Math.cos(a / 2), 0, 0, Math.sin(a / 2), out);
            assertEquals("yaw about Z", a, out[0], 1e-12);
            assertEquals(0.0, out[1], 1e-12);
            assertEquals(0.0, out[2], 1e-12);
        }
        for (double a : new double[] {-1.2, 0.4}) {
            Quaternions.yawPitchRoll(Math.cos(a / 2), Math.sin(a / 2), 0, 0, out);
            assertEquals("pitch about X", a, out[1], 1e-12);
            assertEquals(0.0, out[0], 1e-12);
            Quaternions.yawPitchRoll(Math.cos(a / 2), 0, Math.sin(a / 2), 0, out);
            assertEquals("roll about Y", a, out[2], 1e-12);
            assertEquals(0.0, out[0], 1e-12);
        }
    }

    @Test
    public void aScaledQuaternionIsNormalizedAndZeroIsNaN() {
        Quaternions.yawPitchRoll(2 * Math.cos(0.3), 0, 0, 2 * Math.sin(0.3), out);
        assertEquals(0.6, out[0], 1e-12);
        Quaternions.yawPitchRoll(0, 0, 0, 0, out);
        assertTrue(Double.isNaN(out[0]) && Double.isNaN(out[1]) && Double.isNaN(out[2]));
    }
}
