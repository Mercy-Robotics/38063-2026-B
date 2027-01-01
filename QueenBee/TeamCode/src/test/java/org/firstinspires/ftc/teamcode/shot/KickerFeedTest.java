package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The throw that carries a ball to the raised wheels, at the 10 V limit. */
public class KickerFeedTest {
    @Test
    public void everyBallAboardAndALowBatterySlowTheThrow() {
        assertEquals(3.10, KickerFeed.throwMps(1, 12.0), 0.02);
        assertEquals(2.84, KickerFeed.throwMps(1, 11.0), 0.02);
        assertEquals("the waiting balls drag", 2.73, KickerFeed.throwMps(2, 12.0), 0.02);
        assertEquals(2.36, KickerFeed.throwMps(3, 12.0), 0.02);
        assertEquals("the 10 V limit holds", KickerFeed.throwMps(1, 12.0), KickerFeed.throwMps(1, 13.5), 0.0);
        assertTrue("an unknown battery is no reason to raise", !(KickerFeed.throwMps(1, Double.NaN) >= 2.64));
    }

    /** From a simulated match: lift up, five aboard, and the ball fell back onto the kicker and jammed the gate. */
    @Test
    public void theLiftFeedsNoMoreThanTwoBallsUp() {
        KickerFeed k = new KickerFeed(new ShotParams());
        for (boolean nectar : new boolean[] {false, true}) {
            assertTrue(k.reaches(QbConfig.Lift.TRAVEL_M, 1.0, 2, nectar));
            assertFalse(k.reaches(QbConfig.Lift.TRAVEL_M, 1.0, 3, nectar));
            assertFalse(k.reaches(QbConfig.Lift.TRAVEL_M, 1.0, 5, nectar));
            assertTrue("lift down", k.reaches(0.0, 1.0, 4, nectar));
        }
    }
}
