package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

/** LOCALIZATION.md 9.2 and 9.5: conversion, stamps (latency removed), rings, the band, the median, the stuck clock. */
public class WallSensorsTest {
    private static final long MS = 1_000_000L;

    @Test
    public void convertsStampsAndStoresFreshSamplesOnly() {
        WallSensors s = new WallSensors();
        WallSensorInputs in = new WallSensorInputs();
        int f = WallSensorInputs.LEFT;
        s.setCalibration(f, 0.30303, -0.002, 0.05, 1.0); // an analog face: m per volt
        s.setLatencyS(0.030);
        in.connected[f] = true;
        in.fresh[f] = true;
        in.raw[f] = 0.5;
        in.sampleNs[f] = 100 * MS;
        s.update(in);
        assertTrue(s.freshThisLoop(f));
        assertEquals(1, s.count(f));
        assertEquals(0.30303 * 0.5 - 0.002, s.latestM(f), 1e-12);
        assertEquals(70 * MS, s.timeAtNs(f, 0));
        assertTrue(s.inBand(f));
        in.fresh[f] = false;
        s.update(in);
        assertFalse(s.freshThisLoop(f));
        assertEquals(1, s.count(f));
        in.fresh[f] = true;
        in.connected[f] = false;
        s.update(in);
        assertEquals(1, s.count(f));
        in.connected[f] = true;
        in.raw[f] = Double.NaN;
        in.sampleNs[f] = 120 * MS;
        s.update(in);
        assertEquals(1, s.count(f));
        in.raw[f] = 4.0; // 1.2 m: over the band
        s.update(in);
        assertFalse(s.inBand(f));
    }

    @Test
    public void theRingOverwritesAndTheMedianWindowWorks() {
        WallSensors s = new WallSensors();
        WallSensorInputs in = new WallSensorInputs();
        int f = WallSensorInputs.FRONT;
        s.setCalibration(f, 0.001, 0.0, 0.0, 2.0);
        in.connected[f] = true;
        in.fresh[f] = true;
        double[] mm = {100, 140, 120, 500, 110, 130, 125, 115, 119, 121};
        for (int i = 0; i < mm.length; i++) {
            in.raw[f] = mm[i];
            in.sampleNs[f] = (i + 1) * 20 * MS;
            s.update(in);
        }
        assertEquals(8, s.count(f));
        assertEquals(0.121, s.rangeAtM(f, 0), 1e-12);
        assertEquals(0.119, s.rangeM(f, 200 * MS, 50 * MS), 1e-12); // 160 to 200 ms: 115, 119, 121
        assertEquals(0.0, WallSensors.median(new double[] {0.0}, 1), 0.0);
        assertEquals(2.5, WallSensors.median(new double[] {4, 1, 2, 3}, 4), 0.0);
        assertTrue(Double.isNaN(WallSensors.median(new double[0], 0)));
    }

    @Test
    public void theStuckClockCountsOnlyAnUnchangedRawValue() {
        WallSensors s = new WallSensors();
        WallSensorInputs in = new WallSensorInputs();
        int f = WallSensorInputs.REAR;
        in.connected[f] = true;
        in.fresh[f] = true;
        in.raw[f] = 0.4;
        for (int i = 1; i <= 10; i++) {
            in.sampleNs[f] = i * 20 * MS;
            s.update(in);
        }
        assertEquals(180 * MS, s.sameRawForNs(f, 200 * MS));
        in.raw[f] = 0.41;
        in.sampleNs[f] = 220 * MS;
        s.update(in);
        assertEquals(0L, s.sameRawForNs(f, 220 * MS));
    }
}
