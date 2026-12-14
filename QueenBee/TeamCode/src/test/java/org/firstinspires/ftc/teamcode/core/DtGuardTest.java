package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * TEST-PLAN.md 4.3, the M1 part: one reading gives t, the measured dt, the capped dt (0.05 s), the loop index; a gap
 * over 0.15 s raises LONG_GAP and re-seeds; the first loop re-seeds; loop periods of 8 to 60 ms integrate to the same
 * time. The Kinetic explicit-step checks wait for the mechanisms (M5).
 */
public class DtGuardTest {
    private static final long MS = 1_000_000L;

    @Test
    public void firstLoopSeedsAtZero() {
        DtGuard g = new DtGuard();
        LoopContext c = new LoopContext();
        g.update(c, 123_456_789L);
        assertEquals(0, c.loopIndex);
        assertEquals(0.0, c.tS, 0.0);
        assertEquals(0.0, c.dtS, 0.0);
        assertEquals(0.0, c.dtCappedS, 0.0);
        assertTrue(c.reseed);
        assertFalse(c.longGap);
        assertEquals(123_456_789L, c.nowNs);
    }

    @Test
    public void measuredDtCappedDtAndLongGap() {
        DtGuard g = new DtGuard();
        LoopContext c = new LoopContext();
        long t = 1_000 * MS;
        g.update(c, t);
        t += 20 * MS;
        g.update(c, t);
        assertEquals(1, c.loopIndex);
        assertEquals(0.020, c.dtS, 1e-12);
        assertEquals(0.020, c.dtCappedS, 1e-12);
        assertEquals(0.020, c.tS, 1e-12);
        assertEquals(0.0, c.lastLoopS, 0.0);
        assertFalse(c.reseed);

        t += 65 * MS; // an EH probe loop: capped, not a gap
        g.update(c, t);
        assertEquals(0.065, c.dtS, 1e-12);
        assertEquals(DtGuard.DT_CAP_S, c.dtCappedS, 0.0);
        assertFalse(c.longGap);

        t += 150 * MS; // exactly the limit: not a gap
        g.update(c, t);
        assertFalse(c.longGap);

        t += 151 * MS;
        g.update(c, t);
        assertTrue(c.longGap);
        assertTrue(c.reseed);
        assertEquals(0.0, c.dtCappedS, 0.0);
        assertEquals(0.151, c.dtS, 1e-12);
        assertEquals(1, g.longGaps());

        t += 20 * MS;
        g.update(c, t);
        assertFalse(c.longGap);
        assertFalse(c.reseed);
    }

    @Test
    public void aClockThatStepsBackIsNoTime() {
        DtGuard g = new DtGuard();
        LoopContext c = new LoopContext();
        g.update(c, 100 * MS);
        g.update(c, 90 * MS);
        assertEquals(0.0, c.dtS, 0.0);
        assertEquals(0.0, c.dtCappedS, 0.0);
    }

    @Test
    public void periodsFrom8To60MsIntegrateToTheSameTime() {
        double[] periodsMs = {8, 60, 13, 47, 20, 33, 59, 9, 25, 40};
        DtGuard g = new DtGuard();
        LoopContext c = new LoopContext();
        long t = 0;
        g.update(c, t);
        double integratedS = 0;
        double totalMs = 0;
        for (int rep = 0; rep < 10; rep++) {
            for (double p : periodsMs) {
                t += (long) (p * MS);
                totalMs += p;
                g.update(c, t);
                integratedS += c.dtS;
            }
        }
        assertEquals(totalMs / 1000.0, integratedS, 1e-9);
        assertEquals(totalMs / 1000.0, c.tS, 1e-9);
    }

    @Test
    public void resetStartsANewOpMode() {
        DtGuard g = new DtGuard();
        LoopContext c = new LoopContext();
        g.update(c, 0);
        g.update(c, 500 * MS);
        g.reset();
        g.update(c, 900 * MS);
        assertEquals(0, c.loopIndex);
        assertEquals(0.0, c.tS, 0.0);
        assertEquals(0, g.longGaps());
    }
}
