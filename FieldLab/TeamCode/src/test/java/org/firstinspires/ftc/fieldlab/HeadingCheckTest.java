package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Pinpoint heading against the hub IMU: over the limit the check trips, and the card's guard stops every motor at
 * zero power (AUTO-SPIN lesson; README R-SPIN-1: hold).
 */
public class HeadingCheckTest {
    private static double rad(double deg) {
        return Math.toRadians(deg);
    }

    @Test
    public void agreementWithDifferentZerosPasses() {
        HeadingCheck h = new HeadingCheck();
        assertEquals(10.0, HeadingCheck.LIMIT_DEG, 0.0);
        h.reference(rad(30), rad(-100));
        for (double turn = 0; turn <= 720; turn += 5) {
            assertFalse(h.update(rad(30 + turn), rad(-100 + turn + 3)));
        }
        assertEquals(3.0, h.worstDeg(), 1e-6);
    }

    @Test
    public void overTheLimitTripsAndHolds() {
        HeadingCheck h = new HeadingCheck();
        h.reference(0, 0);
        assertFalse(h.update(rad(9.9), 0));
        assertTrue(h.update(rad(10.1), 0));
        assertTrue("latched", h.update(0, 0));
        assertTrue(h.tripped());
        h.reference(0, 0);
        assertTrue("a trip ignores a new reference", h.tripped());
        assertTrue(h.reason().startsWith("heading disagreement"));
        assertTrue(h.statusLine().contains("TRIPPED"));
        h.reset();
        assertFalse(h.tripped());
    }

    @Test
    public void wrapAroundIsNotADisagreement() {
        HeadingCheck h = new HeadingCheck();
        h.reference(rad(179), rad(-179));
        assertFalse(h.update(rad(-179), rad(-177)));
        assertEquals(0.0, h.disagreementDeg(), 1e-6);
    }

    @Test
    public void aGuardStopsAtZeroPowerOnATrip() {
        int[] zeroes = {0};
        FieldLabGuard g = new FieldLabGuard(FieldLabGuard.Kind.STAND_BACK, FieldLabGuard.Place.NONE, 0,
                () -> zeroes[0]++);
        g.update(0, 0);
        g.begin(0);
        g.update(4_000_000_000L, 0);
        assertTrue(g.running());
        HeadingCheck h = new HeadingCheck();
        h.reference(0, 0);
        if (h.update(rad(25), 0)) {
            g.stop(h.reason());
        }
        assertTrue(g.stopped());
        assertTrue(zeroes[0] > 0);
        assertEquals(0.0, g.clamp(0.4), 0.0);
    }

    @Test
    public void nothingIsComparedBeforeAReferenceOrOnBadReads() {
        HeadingCheck h = new HeadingCheck();
        assertFalse(h.update(rad(90), 0));
        assertEquals(0, h.checks());
        h.reference(Double.NaN, 0);
        assertFalse(h.referenced());
        h.reference(0, 0);
        assertFalse(h.update(Double.NaN, 0));
        assertFalse(h.update(0, Double.POSITIVE_INFINITY));
        assertEquals(0, h.checks());
    }

    @Test
    public void aCustomLimit() {
        HeadingCheck h = new HeadingCheck(5.0);
        h.reference(0, 0);
        assertTrue(h.update(rad(6), 0));
    }

    @Test
    public void anUnreadableHeadingWhileMovingTrips() {
        HeadingCheck h = new HeadingCheck();
        assertFalse("before the reference nothing is compared", h.updateWhileMoving(Double.NaN, 0));
        h.reference(0, 0);
        assertFalse(h.updateWhileMoving(rad(3), rad(2)));
        assertTrue("a failed hub IMU read is a stop, not a pass", h.updateWhileMoving(rad(4), Double.NaN));
        assertTrue(h.reason(), h.reason().contains("hub IMU"));
        assertTrue(h.tripped());
        HeadingCheck p = new HeadingCheck();
        p.reference(0, 0);
        assertTrue(p.updateWhileMoving(Double.POSITIVE_INFINITY, 0));
        assertTrue(p.reason(), p.reason().contains("Pinpoint"));
        p.reset();
        assertFalse(p.tripped());
        assertFalse(p.reason(), p.reason().contains("unreadable"));
    }
}
