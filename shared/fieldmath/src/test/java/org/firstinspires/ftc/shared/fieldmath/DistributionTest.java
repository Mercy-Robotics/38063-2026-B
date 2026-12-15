package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.math.BigDecimal;
import java.util.Arrays;
import java.util.Map;
import java.util.Random;

import org.junit.Test;

/** The Distribution record: from samples, validity, the JSON form, and the sim's inverse-CDF draw. */
public class DistributionTest {
    @Test
    public void fromSamplesGivesExactPercentilesAndBins() {
        double[] s = new double[100];
        for (int i = 0; i < 100; i++) {
            s[i] = (i + 1) * 0.1; // 0.1 .. 10.0 ms
        }
        Distribution d = Distribution.fromSamples(s, 1.0, 5);
        assertEquals(100, d.n);
        assertEquals(5.0, d.p50, 1e-12);
        assertEquals(9.5, d.p95, 1e-12);
        assertEquals(9.9, d.p99, 1e-12);
        assertEquals(10.0, d.max, 1e-12);
        assertEquals(5.05, d.mean, 1e-9);
        long total = 0;
        for (long c : d.bins()) {
            total += c;
        }
        assertEquals(100, total);
        assertEquals("bins 4 and up land in the last bin", 100 - d.bin(0) - d.bin(1) - d.bin(2) - d.bin(3), d.bin(4));
        assertTrue(d.isValid());
        assertEquals(5, d.binCount());
    }

    @Test
    public void validityRules() {
        long[] b = {1, 1};
        assertTrue(new Distribution(2, 1, 2, 2, 2, 1.5, 1, b).isValid());
        assertFalse("p95 below p50", new Distribution(2, 2, 1, 2, 2, 1.5, 1, b).isValid());
        assertFalse("bins do not sum to n", new Distribution(3, 1, 2, 2, 2, 1.5, 1, b).isValid());
        assertFalse("no samples", Distribution.fromSamples(new double[0], 1, 2).isValid());
        assertFalse("negative", new Distribution(2, -1, 2, 2, 2, 0.5, 1, b).isValid());
        assertFalse("NaN", new Distribution(2, Double.NaN, 2, 2, 2, 1.5, 1, b).isValid());
        assertFalse("mean over max", new Distribution(2, 1, 2, 2, 2, 3, 1, b).isValid());
        assertFalse("zero bin width", new Distribution(2, 1, 2, 2, 2, 1.5, 0, b).isValid());
    }

    @Test
    public void jsonFormRoundsToThreeDigitsAndReadsBack() {
        double[] s = {1.23456, 2.34567, 3.45678};
        Distribution d = Distribution.fromSamples(s, 0.1, 200);
        Map<String, Object> j = d.toJson();
        assertEquals(Arrays.asList("n", "p50", "p95", "p99", "max", "mean", "binWidth", "bins"),
                Arrays.asList(j.keySet().toArray()));
        assertEquals(BigDecimal.valueOf(235, 2), j.get("p50")); // 2.35
        assertEquals(BigDecimal.valueOf(346, 2), j.get("max")); // 3.46
        assertEquals(new BigDecimal("0.1"), j.get("binWidth"));
        assertTrue(Distribution.isDistributionJson(j));
        Distribution back = Distribution.fromJson(FieldLabJson.parse(FieldLabJson.write(j)));
        assertEquals(3, back.n);
        assertEquals(2.35, back.p50, 1e-12);
        assertArrayEquals(d.bins(), back.bins());
        assertTrue(back.isValid());
        assertFalse(Distribution.isDistributionJson("x"));
        assertFalse(Distribution.isDistributionJson(FieldLabJson.parse("{\"n\": 1}")));
    }

    @Test
    public void sampleIsTheInverseCdfUniformInsideABin() {
        // 4 samples: two in bin 0 [0, 1), one in bin 1, one in the last bin (2), max 5
        Distribution d = new Distribution(4, 0.5, 1.5, 5, 5, 1.75, 1.0, new long[]{2, 1, 1});
        assertEquals(0.0, d.sample(0.0), 1e-12);
        assertEquals(0.5, d.sample(0.25), 1e-12);
        assertEquals(1.0, d.sample(0.5), 1e-12);
        assertEquals(1.5, d.sample(0.625), 1e-12);
        assertEquals("the last bin runs to max", 3.5, d.sample(0.875), 1e-12);
        assertTrue(d.sample(1.0) < 5.0 + 1e-12);
        assertEquals(0.0, d.sample(-3), 1e-12);
        assertTrue(Double.isNaN(Distribution.fromSamples(new double[0], 1, 3).sample(0.5)));
    }

    @Test
    public void drawsFollowTheHistogram() {
        double[] s = FullFixture.samples(30000, new double[]{14, 16, 20, 40});
        Distribution d = Distribution.fromSamples(s, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS);
        Random r = new Random(7);
        double[] draws = new double[20000];
        for (int i = 0; i < draws.length; i++) {
            draws[i] = d.sample(r.nextDouble());
        }
        assertEquals(d.p50, Stats.percentile(draws, 0.50), d.p50 * 0.05 + 1);
        assertEquals(d.p95, Stats.percentile(draws, 0.95), d.p95 * 0.05 + 1);
    }

    @Test
    public void fromJsonRefusesAWrongShape() {
        try {
            Distribution.fromJson(FieldLabJson.parse("{\"n\": 1, \"p50\": 1}"));
        } catch (IllegalArgumentException expected) {
            return;
        }
        throw new AssertionError("a wrong shape must throw");
    }
}
