package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Percentiles, histograms, the least-squares line, and the first-order fit on known data (TEST-PLAN.md 4.20). */
public class StatsTest {
    private static final double EPS = 1e-12;

    @Test
    public void nearestRankPercentilesOnOneToHundred() {
        double[] v = new double[100];
        for (int i = 0; i < 100; i++) {
            v[i] = 100 - i; // unsorted on purpose
        }
        assertEquals(50, Stats.percentile(v, 0.50), EPS);
        assertEquals(95, Stats.percentile(v, 0.95), EPS);
        assertEquals(99, Stats.percentile(v, 0.99), EPS);
        assertEquals(100, Stats.percentile(v, 1.0), EPS);
        assertEquals(1, Stats.percentile(v, 0.0), EPS);
        assertEquals(50, Stats.median(v), EPS);
        assertEquals("the input is not sorted in place", 100, v[0], EPS);
    }

    @Test
    public void nearestRankOnSmallSets() {
        double[] s = {1, 2, 3, 4, 5};
        assertEquals(3, Stats.nearestRankSorted(s, 5, 0.5), EPS); // rank ceil(2.5) = 3
        assertEquals(5, Stats.nearestRankSorted(s, 5, 0.95), EPS); // rank ceil(4.75) = 5
        assertEquals(1, Stats.nearestRankSorted(s, 1, 0.95), EPS);
        assertTrue(Double.isNaN(Stats.nearestRankSorted(s, 0, 0.5)));
        double[] twenty = new double[20];
        for (int i = 0; i < 20; i++) {
            twenty[i] = i + 1;
        }
        assertEquals("rank exactly 19, no float drift", 19, Stats.nearestRankSorted(twenty, 20, 0.95), EPS);
        assertEquals(10, Stats.nearestRankSorted(twenty, 20, 0.5), EPS);
    }

    @Test(expected = IllegalArgumentException.class)
    public void percentileOutsideZeroToOneIsRefused() {
        Stats.nearestRankSorted(new double[]{1}, 1, 95);
    }

    @Test
    public void meanStdAndMax() {
        double[] v = {2, 4, 4, 4, 5, 5, 7, 9};
        assertEquals(5, Stats.mean(v), EPS);
        assertEquals(Math.sqrt(32.0 / 7), Stats.std(v), EPS);
        assertEquals(9, Stats.max(v, v.length), EPS);
        assertEquals(0, Stats.std(new double[]{3}), EPS);
        assertEquals(10.0 / 3, Stats.mean(v, 3), EPS); // the first 3 values only
    }

    @Test
    public void histogramBinsFromZeroWithOverflow() {
        double[] v = {-1, 0, 0.05, 0.1, 0.35, 0.99, 1.0, 7};
        long[] bins = new long[10];
        Stats.histogram(v, v.length, 0.1, bins);
        // -1, 0, 0.05 in bin 0; 0.1 in 1; 0.35 in 3; 0.99, 1.0, and 7 in the last bin (9)
        assertArrayEquals(new long[]{3, 1, 0, 1, 0, 0, 0, 0, 0, 3}, bins);
        assertEquals(0, Stats.binOf(Double.NaN, 1, 5));
        assertEquals(4, Stats.binOf(1e9, 1, 5));
    }

    @Test
    public void leastSquaresLine() {
        double[] x = {0, 1, 2, 3, 4};
        double[] y = {1, 3, 5, 7, 9};
        Stats.Line l = Stats.fitLine(x, y);
        assertEquals(2, l.slope, EPS);
        assertEquals(1, l.intercept, EPS);
        assertEquals(1, l.r2, EPS);
        assertEquals(11, l.at(5), EPS);
        Stats.Line noisy = Stats.fitLine(new double[]{0, 1, 2, 3}, new double[]{0, 1.1, 1.9, 3.0});
        assertEquals(0.98, noisy.slope, 1e-9);
        assertTrue(noisy.r2 > 0.99 && noisy.r2 < 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void lineNeedsDistinctX() {
        Stats.fitLine(new double[]{1, 1}, new double[]{2, 3});
    }

    @Test
    public void firstOrderFitRecoversAKnownResponse() {
        int n = 50;
        double[] t = new double[n];
        double[] y = new double[n];
        for (int i = 0; i < n; i++) {
            t[i] = i * 0.02;
            y[i] = 5 + (1 - 5) * StrictMath.exp(-t[i] / 0.15);
        }
        Stats.FirstOrder f = Stats.fitFirstOrder(t, y);
        assertEquals(5, f.finalValue, 1e-6);
        assertEquals(1, f.initialValue, 1e-6);
        assertEquals(0.15, f.tau, 1e-6);
        assertTrue(f.rms < 1e-6);
        assertEquals(y[10], f.at(t[10]), 1e-6);
    }
}
