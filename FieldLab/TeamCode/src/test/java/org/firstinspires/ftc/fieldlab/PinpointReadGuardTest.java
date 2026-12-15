package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** NaN, infinite, and exactly (0, 0, 0) Pinpoint reads are rejected and counted (AUTO-SPIN lesson; M2-PLAN.md G18). */
public class PinpointReadGuardTest {
    @Test
    public void goodReadsPass() {
        PinpointReadGuard g = new PinpointReadGuard();
        assertTrue(g.accept(12.5, -3.0, 0.1));
        assertTrue(g.accept(0.0, 0.0, 0.001));
        assertTrue(g.accept(0.0, 1e-9, 0.0));
        assertEquals(3, g.accepted());
        assertEquals(0, g.rejected());
        assertEquals(PinpointReadGuard.Reject.NONE, g.last());
    }

    @Test
    public void badReadsAreRejectedAndCountedByReason() {
        PinpointReadGuard g = new PinpointReadGuard();
        assertFalse(g.accept(Double.NaN, 0, 0));
        assertFalse(g.accept(1, Double.NaN, 0));
        assertFalse(g.accept(1, 1, Double.NaN));
        assertEquals(PinpointReadGuard.Reject.NAN, g.last());
        assertFalse(g.accept(Double.POSITIVE_INFINITY, 0, 0));
        assertFalse(g.accept(0, Double.NEGATIVE_INFINITY, 0));
        assertEquals(PinpointReadGuard.Reject.INFINITE, g.last());
        assertFalse(g.accept(0.0, 0.0, 0.0));
        assertFalse(g.accept(-0.0, 0.0, -0.0));
        assertEquals(PinpointReadGuard.Reject.ZERO, g.last());
        assertEquals(3, g.nanCount());
        assertEquals(2, g.infiniteCount());
        assertEquals(2, g.zeroCount());
        assertEquals(7, g.rejected());
        assertEquals(0, g.accepted());
        assertTrue(g.statusLine().contains("7 rejected"));
    }

    @Test
    public void checkDoesNotCount() {
        PinpointReadGuard g = new PinpointReadGuard();
        assertEquals(PinpointReadGuard.Reject.ZERO, PinpointReadGuard.check(0, 0, 0));
        assertEquals(0, g.rejected());
    }

    @Test
    public void aReadThatIsNotReadyIsRejectedAndCounted() {
        PinpointReadGuard g = new PinpointReadGuard();
        assertFalse(g.accept(10, 20, 0.5, false));
        assertEquals(PinpointReadGuard.Reject.NOT_READY, g.last());
        assertEquals(1, g.notReadyCount());
        assertEquals(1, g.rejected());
        assertTrue(g.accept(10, 20, 0.5, true));
        assertTrue(g.statusLine().contains("not READY 1"));
    }

    @Test
    public void aZeroReadStillHasUsableCounts() {
        assertTrue(PinpointReadGuard.countsUsable(PinpointReadGuard.Reject.NONE));
        assertTrue("a just-zeroed still Pinpoint reads (0, 0, 0)",
                PinpointReadGuard.countsUsable(PinpointReadGuard.Reject.ZERO));
        assertFalse(PinpointReadGuard.countsUsable(PinpointReadGuard.Reject.NOT_READY));
        assertFalse(PinpointReadGuard.countsUsable(PinpointReadGuard.Reject.NAN));
        assertFalse(PinpointReadGuard.countsUsable(PinpointReadGuard.Reject.INFINITE));
        // The still check keeps counting through (0, 0, 0) reads, so a zeroed card never waits forever.
        StillCheck still = new StillCheck();
        PinpointReadGuard g = new PinpointReadGuard();
        for (long t = 0; t <= 1_200_000_000L; t += 20_000_000L) {
            g.accept(0.0, 0.0, 0.0);
            still.update(t, 0, 0, PinpointReadGuard.countsUsable(g.last()));
        }
        assertTrue(still.still());
    }
}
