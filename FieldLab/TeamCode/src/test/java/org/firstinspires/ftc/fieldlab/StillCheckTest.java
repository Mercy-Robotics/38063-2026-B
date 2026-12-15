package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A Pinpoint re-zero only after 1 s still (AUTO-SPIN lesson; M2-PLAN.md G18, README L2 amended). */
public class StillCheckTest {
    private static final long MS = 1_000_000L;

    @Test
    public void stillAfterOneSecondOfUnchangedCounts() {
        StillCheck s = new StillCheck();
        assertEquals(1.0, StillCheck.STILL_S, 0.0);
        assertFalse("no sample yet", s.still());
        for (long t = 0; t < 1000; t += 10) {
            s.update(t * MS, 100, -50, true);
            assertFalse("t=" + t, s.still());
        }
        s.update(1000 * MS, 100, -50, true);
        assertTrue(s.still());
        assertEquals(1.0, s.stillSeconds(), 1e-9);
    }

    @Test
    public void anyPodMotionRestartsTheSecond() {
        StillCheck s = new StillCheck();
        s.update(0, 0, 0, true);
        s.update(900 * MS, 0, StillCheck.STILL_TICKS + 1, true);
        s.update(1500 * MS, 0, StillCheck.STILL_TICKS + 1, true);
        assertFalse(s.still());
        s.update(1900 * MS, 0, StillCheck.STILL_TICKS + 1, true);
        assertTrue(s.still());
        s.update(1910 * MS, -StillCheck.STILL_TICKS - 1, StillCheck.STILL_TICKS + 1, true);
        assertFalse("the X pod moved", s.still());
    }

    @Test
    public void ditherWithinTheTicksIsStill() {
        StillCheck s = new StillCheck();
        s.update(0, 10, 10, true);
        s.update(500 * MS, 10 + StillCheck.STILL_TICKS, 10 - StillCheck.STILL_TICKS, true);
        s.update(1000 * MS, 10, 10, true);
        assertTrue(s.still());
    }

    @Test
    public void aSlowCreepIsNotStill() {
        // Measured against the window's first counts, so a slow drift never looks still.
        StillCheck s = new StillCheck();
        int x = 0;
        for (long t = 0; t <= 3000; t += 100) {
            s.update(t * MS, x, 0, true);
            x += 1;
            assertFalse("t=" + t, s.still());
        }
        assertFalse(s.still());
    }

    @Test
    public void anInvalidReadRestarts() {
        StillCheck s = new StillCheck();
        s.update(0, 5, 5, true);
        s.update(990 * MS, 5, 5, false);
        s.update(1100 * MS, 5, 5, true);
        assertFalse(s.still());
        s.update(2100 * MS, 5, 5, true);
        assertTrue(s.still());
        s.reset();
        assertFalse(s.still());
        assertEquals(0.0, s.stillSeconds(), 0.0);
    }

    @Test
    public void theScreenSaysWhetherAZeroIsAllowed() {
        StillCheck s = new StillCheck();
        s.update(0, 0, 0, true);
        assertTrue(s.statusLine().startsWith("Still: no"));
        s.update(1000 * MS, 0, 0, true);
        assertTrue(s.statusLine().startsWith("Still: yes"));
    }
}
