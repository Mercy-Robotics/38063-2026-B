package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class IndexerPowerLimitTest {
    private static final double READ_S = 0.2;
    private final IndexerPowerLimit limit = new IndexerPowerLimit();
    private final HubInputs hub = new HubInputs();
    private final IndexerOutputs out = new IndexerOutputs();
    private double t;

    {
        limit.directionVerified = true;
    }

    private void read(double volts) {
        t += READ_S;
        hub.batteryV = volts;
        hub.batteryFresh = true;
        limit.update(t, hub);
        limit.apply(out);
    }

    /** Loops with no new reading. */
    private void quiet(double seconds) {
        hub.batteryFresh = false;
        for (double end = t + seconds; t < end; t += 0.02) {
            limit.update(t, hub);
        }
        limit.apply(out);
    }

    private void fallback() {
        assertEquals(0.72, out.limited(1.0), 0.0);
        assertEquals(-0.21, out.limited(-1.0), 0.0);
    }

    @Test
    public void theVoltsAreTheSameOnEveryBattery() {
        for (double v : new double[] {12.0, 13.0, 13.8}) {
            IndexerPowerLimit fresh = new IndexerPowerLimit();
            fresh.directionVerified = true;
            hub.batteryV = v;
            hub.batteryFresh = true;
            fresh.update(0.0, hub);
            fresh.apply(out);
            assertEquals(10.0, out.limited(1.0) * v, 1e-9);
            assertEquals(-3.0, out.limited(-1.0) * v, 1e-9);
            assertEquals(0.3, out.limited(0.3), 0.0);
            assertEquals(1.0, fresh.feedFrac(v), 1e-9);
        }
        assertTrue(Double.isNaN(out.limited(Double.NaN)));
    }

    /** A reversed motor runs backward on a forward command, so both ways get the reverse limit. */
    @Test
    public void anUncheckedDirectionGets3VoltsBothWays() {
        limit.directionVerified = false;
        limit.apply(out);
        assertEquals("no reading yet: the safe start", 0.21, new IndexerOutputs().maxReversePower, 0.0);
        read(13.0);
        assertEquals(3.0, out.limited(1.0) * 13.0, 1e-9);
        assertEquals(-3.0, out.limited(-1.0) * 13.0, 1e-9);
        assertEquals(0.3, limit.feedFrac(13.0), 1e-9);
        quiet(2.5);
        assertEquals(0.21, out.limited(1.0), 0.0);
    }

    @Test
    public void aSagNeverRaisesThePowerUntilItHasLasted() {
        read(13.0);
        for (int i = 0; i < 4; i++) {
            read(10.5);
            assertEquals("the old high reading holds", 10.0 / 13.0, out.limited(1.0), 1e-9);
        }
        assertEquals("the feed knows it gets less", 10.5 / 13.0, limit.feedFrac(10.5), 1e-9);
        read(13.0);
        assertEquals("recovered", 10.0, out.limited(1.0) * 13.0, 1e-9);
        for (int i = 0; i < 12; i++) {
            read(10.5);
        }
        assertEquals("a lasting 10.5 V counts as 12 V, it may recover", 10.0 / 12.0,
                out.limited(1.0), 1e-9);
        assertEquals(-3.0 / 12.0, out.limited(-1.0), 1e-9);
    }

    @Test
    public void missingStaleAndImplausibleReadingsUseTheFallback() {
        quiet(0.02);
        fallback();
        for (double bad : new double[] {Double.NaN, 0.0, 5.0, 20.0, Double.POSITIVE_INFINITY}) {
            read(bad);
            fallback();
        }
        read(11.0);
        read(Double.NaN);
        assertEquals("one bad reading changes nothing", 10.0 / 12.0, out.limited(1.0), 1e-9);
        quiet(0.5);
        assertEquals(10.0 / 12.0, out.limited(1.0), 1e-9);
        quiet(1.0);
        fallback();
    }
}
