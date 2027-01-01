package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The throw that carries a ball to the raised wheels, at the 10 V limit. */
public class KickerFeedTest {
    @Test
    public void everyBallAboardAndALowBatterySlowTheThrow() {
        assertEquals(3.26, KickerFeed.throwMps(1, 12.0), 0.02);
        assertEquals(2.98, KickerFeed.throwMps(1, 11.0), 0.02);
        assertEquals(2.85, KickerFeed.throwMps(4, 12.0), 0.02);
        assertEquals(2.61, KickerFeed.throwMps(4, 11.0), 0.02);
        assertEquals("the 10 V limit holds", KickerFeed.throwMps(1, 12.0), KickerFeed.throwMps(1, 13.5), 0.0);
        assertTrue("an unknown battery is no reason to raise", !(KickerFeed.throwMps(1, Double.NaN) >= 2.64));
    }
}
