package org.firstinspires.ftc.teamcode.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/** The 3-state helpers (Joseph form symmetric and positive, solves, floors). */
public class Kalman3Test {
    private final Kalman3 k = new Kalman3();

    /** Symmetric within {@code tol} and positive definite (Sylvester's leading minors). */
    private static boolean symmetricPositive(double[] p, double tol) {
        if (Math.abs(p[1] - p[3]) > tol || Math.abs(p[2] - p[6]) > tol || Math.abs(p[5] - p[7]) > tol) {
            return false;
        }
        double m2 = p[0] * p[4] - p[1] * p[3];
        double m3 = p[0] * (p[4] * p[8] - p[5] * p[7]) - p[1] * (p[3] * p[8] - p[5] * p[6])
                + p[2] * (p[3] * p[7] - p[4] * p[6]);
        return p[0] > 0 && m2 > 0 && m3 > 0;
    }

    @Test
    public void josephUpdateMatchesTheTextbookFormAndStaysSymmetricPositive() {
        double[] p = {0.04, 0.01, 0.002, 0.01, 0.09, -0.003, 0.002, -0.003, 0.01};
        double[] d = new double[3];
        double[] ref = p.clone();
        double d2 = k.update1(p, 1, 0, 0.2, 0.0004, 0.05, d);
        // textbook: S = H P H^T + R; K = P H^T / S; P' = P - K H P
        double[] ph = {ref[0] + 0.2 * ref[2], ref[3] + 0.2 * ref[5], ref[6] + 0.2 * ref[8]};
        double s = ph[0] + 0.2 * ph[2] + 0.0004;
        assertEquals(0.05 * 0.05 / s, d2, 1e-12);
        for (int i = 0; i < 3; i++) {
            assertEquals(ph[i] / s * 0.05, d[i], 1e-12);
            for (int j = 0; j < 3; j++) {
                assertEquals(ref[3 * i + j] - ph[i] * ph[j] / s, p[3 * i + j], 1e-12);
            }
        }
        assertTrue(symmetricPositive(p, 1e-12));
    }

    @Test
    public void manyRandomUpdatesKeepPSymmetricAndPositive() {
        Random r = new Random(3);
        double[] p = new double[9];
        Kalman3.diag(p, 0.01, 0.01, 0.001);
        double[] d = new double[3];
        double[] h = new double[6];
        double[] r4 = {1e-6, 0, 0, 1e-6};
        double[] f = new double[9];
        double[] q = new double[9];
        for (int i = 0; i < 5000; i++) {
            Kalman3.diag(f, 1, 1, 1);
            f[2] = r.nextGaussian() * 0.02;
            f[5] = r.nextGaussian() * 0.02;
            Kalman3.diag(q, 1e-7, 1e-7, 1e-8);
            k.predict(p, f, q);
            if (i % 2 == 0) {
                k.update1(p, r.nextGaussian(), r.nextGaussian(), r.nextGaussian() * 0.2, 1e-8, r.nextGaussian() * 1e-3,
                        d);
            } else {
                h[0] = 1;
                h[2] = r.nextGaussian() * 0.2;
                h[4] = 1;
                h[5] = r.nextGaussian() * 0.2;
                k.update2(p, h, r4, 1e-3, -1e-3, d);
            }
            assertTrue("step " + i, symmetricPositive(p, 1e-15));
        }
    }

    @Test
    public void choleskySolveAndInverse() {
        double[] m = {4, 1, 0.5, 0, 1, 3, 0.2, 0.1, 0.5, 0.2, 2, 0.3, 0, 0.1, 0.3, 1};
        double[] x = new double[4];
        assertTrue(k.cholSolve(m, 4, new double[] {1, 2, 3, 4}, x));
        for (int i = 0; i < 4; i++) {
            double sum = 0;
            for (int j = 0; j < 4; j++) {
                sum += m[4 * i + j] * x[j];
            }
            assertEquals(i + 1.0, sum, 1e-12);
        }
        double[] inv = new double[16];
        assertTrue(k.invertSpd(m, 4, inv));
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                double sum = 0;
                for (int t = 0; t < 4; t++) {
                    sum += m[4 * i + t] * inv[4 * t + j];
                }
                assertEquals(i == j ? 1.0 : 0.0, sum, 1e-12);
            }
        }
        assertFalse(k.invertSpd(new double[] {1, 2, 2, 1}, 2, new double[4]));
    }

    @Test
    public void floorsRaiseOnlyTheSmallDiagonal() {
        double[] p = new double[9];
        Kalman3.diag(p, 1e-8, 0.01, 1e-9);
        Kalman3.floor(p, 25e-6, 25e-6, 1e-6);
        assertEquals(25e-6, p[0], 1e-18);
        assertEquals(0.01, p[4], 1e-18);
        assertEquals(1e-6, p[8], 1e-18);
    }
}
