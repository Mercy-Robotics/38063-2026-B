package org.firstinspires.ftc.teamcode.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** SHOT-PHYSICS.md 12.1, 19: the A&S 26.2.17 normal CDF (absolute error under 7.5e-8) and its density. */
public class NormalCdfTest {
    @Test
    public void knownValuesWithinTheFormulasError() {
        // reference values of the standard normal CDF
        double[][] ref = {
                {0.0, 0.5},
                {0.5, 0.6914624612740131},
                {1.0, 0.8413447460685429},
                {1.6448536269514722, 0.95},
                {1.959963984540054, 0.975},
                {2.0, 0.9772498680518208},
                {3.0, 0.9986501019683699},
                {-1.0, 0.15865525393145707},
                {-2.326347874040841, 0.01},
                {-4.0, 3.167124183311992e-05},
        };
        for (double[] r : ref) {
            assertEquals("Phi(" + r[0] + ")", r[1], NormalCdf.cdf(r[0]), 7.5e-8);
            assertEquals(NormalCdf.cdf(r[0]), NormalCdf.phi(r[0]), 0.0);
        }
    }

    @Test
    public void symmetricMonotoneAndBounded() {
        double last = -1.0;
        for (int i = -800; i <= 800; i++) {
            double z = i * 0.01;
            double p = NormalCdf.cdf(z);
            assertTrue(p >= 0.0 && p <= 1.0);
            assertTrue("monotone at " + z, p >= last);
            last = p;
            if (i != 0) { // at 0 both sides take the same branch: 0.5 within the formula's 7.5e-8
                assertEquals(1.0, p + NormalCdf.cdf(-z), 1e-15);
            }
        }
        assertEquals(1.0, NormalCdf.cdf(39.0), 0.0);
        assertEquals(0.0, NormalCdf.cdf(-39.0), 0.0);
        assertTrue(Double.isNaN(NormalCdf.cdf(Double.NaN)));
    }

    @Test
    public void densityAndInterval() {
        assertEquals(NormalCdf.INV_SQRT_2PI, NormalCdf.pdf(0.0), 0.0);
        assertEquals(0.24197072451914337, NormalCdf.pdf(1.0), 1e-15);
        assertEquals(0.6826894921370859, NormalCdf.interval(-1.0, 1.0), 1.5e-7);
        assertEquals(0.0, NormalCdf.interval(1.0, -1.0), 0.0);
        assertEquals(0.0, NormalCdf.interval(1.0, 1.0), 0.0);
    }
}
