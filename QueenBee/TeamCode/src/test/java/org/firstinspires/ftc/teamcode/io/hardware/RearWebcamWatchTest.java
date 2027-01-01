package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.junit.Test;

/** When the back webcam closes so the front one keeps working. */
public class RearWebcamWatchTest {
    /** The fault after {@code seconds} of 50 Hz loops, or null. */
    private static String run(double seconds, boolean streams, double newFramesUntilS, double frontFps) {
        RearWebcamIOHardware.Watch w = new RearWebcamIOHardware.Watch();
        for (int i = 0; i < seconds * 50; i++) {
            double t = i * 0.02;
            String f = w.check(t, streams, 1 + (long) (Math.min(t, newFramesUntilS) * 10), true, frontFps);
            if (f != null) {
                return f;
            }
        }
        return null;
    }

    @Test
    public void itStaysWhileBothWebcamsKeepUp() {
        assertNull(run(10.0, true, 99.0, 30.0));
        assertNull("the front has not started yet", run(10.0, true, 99.0, Double.NaN));
    }

    @Test
    public void itGoesWhenItFailsOrSlowsTheFront() {
        assertEquals("REAR_CAM_NO_STREAM", run(4.0, false, 0.0, 30.0));
        assertEquals("REAR_CAM_STALE", run(4.0, true, 2.0, 30.0));
        assertEquals("REAR_CAM_STARVES_FRONT", run(4.0, true, 99.0, 15.0));
    }
}
