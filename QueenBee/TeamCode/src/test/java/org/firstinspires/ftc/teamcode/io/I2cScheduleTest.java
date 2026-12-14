package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.junit.Test;

/**
 * TEST-PLAN.md 4.4: 10,000 loops of the ARCHITECTURE.md 5.5 pacing. No two paced reads share a loop (the burst excluded);
 * a burst loop holds the burst plus at most one paced read and skips the routine IMU slot; the front poll runs only on
 * its slot (mod 3, mod 2 while docking) and only while armed; a range read follows only a ready status, at most once per
 * measurement period, never every loop; nothing due is lost.
 */
public class I2cScheduleTest {
    @Test
    public void tenThousandLoopsKeepThePacedRule() {
        I2cSchedule s = new I2cSchedule();
        SplittableRandom rnd = new SplittableRandom(38063);
        int battery = 0;
        int imu = 0;
        int frontPolls = 0;
        int rangeReads = 0;
        long lastRangeLoop = -10;
        boolean lastWasRange = false;
        double tS = 0;
        for (long loop = 0; loop < 10_000; loop++) {
            tS += 0.012 + rnd.nextDouble() * 0.02;
            boolean armed = (loop / 500) % 2 == 0;
            boolean docking = armed && (loop / 250) % 2 == 1;
            boolean burst = (loop / 300) % 5 == 2;
            s.plan(loop, armed, docking, burst, false);
            assertTrue("loop " + loop, s.pacedThisLoop() <= 1);
            assertEquals(burst, s.imuBurst);
            if (burst) {
                assertFalse("routine IMU skipped during a burst", s.imu);
            }
            if (s.frontPoll) {
                frontPolls++;
                assertTrue(armed);
                assertEquals(0, loop % (docking ? I2cSchedule.FRONT_MOD_DOCKING : I2cSchedule.FRONT_MOD));
                boolean ready = rnd.nextBoolean();
                if (s.allowRangeRead(ready, tS)) {
                    rangeReads++;
                    assertTrue(ready);
                    assertFalse("never a range read every loop", lastWasRange && lastRangeLoop == loop - 1);
                    lastRangeLoop = loop;
                    lastWasRange = true;
                } else {
                    lastWasRange = false;
                }
            } else {
                assertFalse("no range read without a poll", s.allowRangeRead(true, tS));
                lastWasRange = false;
            }
            if (armed && loop % (docking ? 2 : 3) == 0) {
                assertTrue(s.frontPoll);
            }
            if (s.battery) {
                battery++;
            }
            if (s.imu) {
                imu++;
            }
        }
        assertEquals("every battery slot is served once", 1000, battery);
        assertTrue("IMU served on its slots outside bursts", imu > 250 && imu <= 400);
        assertTrue(frontPolls > 1000);
        assertTrue(rangeReads > 100 && rangeReads < frontPolls);
        assertEquals(rangeReads, s.rangeReads());
    }

    @Test
    public void aDueReadWaitsForTheNextFreeLoop() {
        I2cSchedule s = new I2cSchedule();
        // loop 21: battery slot (21 mod 10 = 1) clashes with the front poll (21 mod 3 = 0)
        s.plan(21, true, false, false, false);
        assertTrue(s.frontPoll);
        assertFalse(s.battery);
        s.plan(22, true, false, false, false);
        assertTrue(s.battery);
        // loop 27: IMU slot (27 mod 25 = 2) clashes with the front poll
        s.plan(27, true, false, false, false);
        assertFalse(s.imu);
        s.plan(28, true, false, false, false);
        assertTrue(s.imu);
    }

    @Test
    public void dockingMovesBatteryAndImuToOddLoops() {
        I2cSchedule s = new I2cSchedule();
        for (long loop = 0; loop < 200; loop++) {
            s.plan(loop, true, true, false, false);
            if (s.battery || s.imu) {
                assertEquals(1, loop % 2);
            }
        }
    }

    @Test
    public void theEhProbeTakesAFreeSlotFirst() {
        I2cSchedule s = new I2cSchedule();
        s.plan(1, false, false, false, true); // battery is due too
        assertTrue(s.ehProbe);
        assertFalse(s.battery);
        s.plan(2, false, false, false, false);
        assertFalse(s.ehProbe);
        assertTrue("IMU (due at 2) before the waiting battery", s.imu);
        s.plan(3, false, false, false, false);
        assertTrue(s.battery);
    }

    @Test
    public void rangeReadsAreAtMostOncePerMeasurementPeriod() {
        I2cSchedule s = new I2cSchedule();
        s.plan(0, true, true, false, false);
        assertTrue(s.allowRangeRead(true, 1.000));
        s.plan(2, true, true, false, false);
        assertFalse(s.allowRangeRead(true, 1.020));
        s.plan(4, true, true, false, false);
        assertTrue(s.allowRangeRead(true, 1.040));
    }
}
