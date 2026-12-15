package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** LOCALIZATION.md 13.2: distance and turn, the drift flag with hysteresis, a step as a relocalization, records. */
public class DriftMeterTest {
    private static final long MS = 1_000_000L;

    @Test
    public void accumulatesDistanceTurnAndCorrections() {
        DriftMeter d = new DriftMeter();
        for (int i = 0; i < 100; i++) {
            d.loop(i * 20 * MS, 0.02, 0.01, -0.01, 0.001, 0, 0.0001, 0, 0, 0.1, 1.5, 0.02, 0.01, TiltState.LEVEL);
        }
        assertEquals(1.0, d.distanceM(), 1e-9);
        assertEquals(1.0, d.turnRad(), 1e-9);
        assertEquals(0.1, d.correctionTotalXM(), 1e-9);
        assertEquals(1.0, d.fixCoverage(), 1e-9);
        assertEquals(0.02, d.maxPosSigmaM(), 0.0);
    }

    @Test
    public void driftingTurnsOnAboveAndOffBelowWithHysteresis() {
        DriftMeter d = new DriftMeter();
        d.setLimits(0.025, 0.015, 0.05);
        long t = 0;
        double gap = 0;
        for (int i = 0; i < 100; i++) { // 40 mm/s
            t += 20 * MS;
            gap += 0.040 * 0.02;
            d.loop(t, 0.02, 0.01, 0, 0, 0, 0, gap, 0, 0, 1.5, 0.02, 0.01, TiltState.LEVEL);
        }
        assertTrue(d.drifting());
        assertEquals(0.040, d.driftSlopeMps(), 0.002);
        for (int i = 0; i < 100; i++) { // 20 mm/s: between the limits, stays on
            t += 20 * MS;
            gap += 0.020 * 0.02;
            d.loop(t, 0.02, 0.01, 0, 0, 0, 0, gap, 0, 0, 1.5, 0.02, 0.01, TiltState.LEVEL);
        }
        assertTrue(d.drifting());
        for (int i = 0; i < 100; i++) { // still: off
            t += 20 * MS;
            d.loop(t, 0.02, 0.0, 0, 0, 0, 0, gap, 0, 0, 1.5, 0.02, 0.01, TiltState.LEVEL);
        }
        assertFalse(d.drifting());
    }

    @Test
    public void aStepIsARelocalizationNotDrift() {
        DriftMeter d = new DriftMeter();
        long t = 0;
        for (int i = 0; i < 60; i++) {
            t += 20 * MS;
            double gap = i == 30 ? 0.2 : (i > 30 ? 0.2 : 0.0); // one 200 mm tag fix
            d.loop(t, 0.02, 0.01, 0, 0, 0, 0, gap, 0, 0, 1.5, 0.02, 0.01, TiltState.LEVEL);
            assertFalse(d.drifting());
        }
        assertEquals(1, d.relocalizations());
    }

    @Test
    public void recordsCountReasonsAndNis() {
        DriftMeter d = new DriftMeter();
        UpdateRecord r = new UpdateRecord();
        for (int i = 0; i < 10; i++) {
            r.clear();
            r.source = UpdateRecord.SOURCE_WALL;
            r.accepted = true;
            r.nu = 0.002;
            r.d2 = 2.0;
            r.dof = 1;
            d.record(r);
        }
        r.clear();
        r.source = UpdateRecord.SOURCE_WALL;
        r.reject(RejectReason.BLOCKED);
        d.record(r);
        r.clear();
        r.source = UpdateRecord.SOURCE_TAG;
        r.reject(RejectReason.EST_JUMP);
        r.estDecision = 5;
        d.record(r);
        assertEquals(10, d.accepted(UpdateRecord.SOURCE_WALL));
        assertEquals(2.0, d.nis(UpdateRecord.SOURCE_WALL), 1e-12);
        assertEquals(0.002, d.nuMean(UpdateRecord.SOURCE_WALL), 1e-12);
        assertEquals(1, d.count(RejectReason.BLOCKED));
        assertEquals(1, d.count(RejectReason.EST_JUMP));
        assertEquals(1, d.estimatorCount(5));
    }
}
