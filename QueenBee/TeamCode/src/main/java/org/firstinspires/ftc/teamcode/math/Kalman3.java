package org.firstinspires.ftc.teamcode.math;

/**
 * Fixed-size filter math for the localization correction layer (LOCALIZATION.md 7.1 to 7.3): 3 x 3 covariances in
 * row-major {@code double[9]}, 1-row and 2-row Kalman updates in Joseph form, and small symmetric positive solves (3 x 3
 * and 4 x 4 Cholesky) for the tag solve. Every method works in caller-owned arrays and this instance's scratch, so
 * nothing is allocated after construction. One instance per owner (the scratch is not shared between threads).
 * Pure Java.
 */
public final class Kalman3 {
    private final double[] k = new double[6];
    private final double[] a = new double[9];
    private final double[] b = new double[9];
    private final double[] c = new double[16];

    // ------------------------------------------------------------------------------------------------ 3 x 3 helpers

    /** {@code out = m}. */
    public static void copy(double[] m, double[] out) {
        System.arraycopy(m, 0, out, 0, 9);
    }

    /** Sets {@code p} to diag(d0, d1, d2). */
    public static void diag(double[] p, double d0, double d1, double d2) {
        for (int i = 0; i < 9; i++) {
            p[i] = 0.0;
        }
        p[0] = d0;
        p[4] = d1;
        p[8] = d2;
    }

    /** Averages the off-diagonal pairs (removes rounding asymmetry). */
    public static void symmetrize(double[] p) {
        double v = 0.5 * (p[1] + p[3]);
        p[1] = v;
        p[3] = v;
        v = 0.5 * (p[2] + p[6]);
        p[2] = v;
        p[6] = v;
        v = 0.5 * (p[5] + p[7]);
        p[5] = v;
        p[7] = v;
    }

    /** {@code out = x * y} (3 x 3; {@code out} may not alias an input). */
    public static void mul(double[] x, double[] y, double[] out) {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                out[3 * i + j] = x[3 * i] * y[j] + x[3 * i + 1] * y[3 + j] + x[3 * i + 2] * y[6 + j];
            }
        }
    }

    /** {@code out = x * y^T} (3 x 3; {@code out} may not alias an input). */
    public static void mulT(double[] x, double[] y, double[] out) {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                out[3 * i + j] = x[3 * i] * y[3 * j] + x[3 * i + 1] * y[3 * j + 1] + x[3 * i + 2] * y[3 * j + 2];
            }
        }
    }

    /** True if {@code p} is symmetric within {@code tol} and positive definite (Sylvester's leading minors). */
    public static boolean symmetricPositive(double[] p, double tol) {
        if (Math.abs(p[1] - p[3]) > tol || Math.abs(p[2] - p[6]) > tol || Math.abs(p[5] - p[7]) > tol) {
            return false;
        }
        double m1 = p[0];
        double m2 = p[0] * p[4] - p[1] * p[3];
        double m3 = p[0] * (p[4] * p[8] - p[5] * p[7]) - p[1] * (p[3] * p[8] - p[5] * p[6])
                + p[2] * (p[3] * p[7] - p[4] * p[6]);
        return m1 > 0 && m2 > 0 && m3 > 0;
    }

    // ------------------------------------------------------------------------------------------------ predict

    /**
     * {@code p <- f p f^T + q} in place.
     *
     * @param f the 3 x 3 Jacobian (row-major)
     * @param q the 3 x 3 process noise (row-major), added after the transform
     */
    public void predict(double[] p, double[] f, double[] q) {
        mul(f, p, a);
        mulT(a, f, b);
        for (int i = 0; i < 9; i++) {
            p[i] = b[i] + q[i];
        }
        symmetrize(p);
    }

    // ------------------------------------------------------------------------------------------------ updates

    /** {@code h p h^T} for one row {@code h = (h0, h1, h2)}. */
    public static double rowVariance(double[] p, double h0, double h1, double h2) {
        double t0 = p[0] * h0 + p[1] * h1 + p[2] * h2;
        double t1 = p[3] * h0 + p[4] * h1 + p[5] * h2;
        double t2 = p[6] * h0 + p[7] * h1 + p[8] * h2;
        return h0 * t0 + h1 * t1 + h2 * t2;
    }

    /**
     * One-row update in Joseph form: {@code S = h P h^T + r}, {@code K = P h^T / S}, {@code delta = K nu},
     * {@code P <- (I - K h) P (I - K h)^T + K r K^T}.
     *
     * @param delta3 receives the state correction (x, y, heading)
     * @return the innovation's squared Mahalanobis distance {@code nu^2 / S} (NaN, and nothing changed, if S is not
     *     positive and finite)
     */
    public double update1(double[] p, double h0, double h1, double h2, double r, double nu, double[] delta3) {
        double s = rowVariance(p, h0, h1, h2) + r;
        if (!(s > 0) || Double.isInfinite(s) || Double.isNaN(nu)) {
            delta3[0] = 0.0;
            delta3[1] = 0.0;
            delta3[2] = 0.0;
            return Double.NaN;
        }
        double k0 = (p[0] * h0 + p[1] * h1 + p[2] * h2) / s;
        double k1 = (p[3] * h0 + p[4] * h1 + p[5] * h2) / s;
        double k2 = (p[6] * h0 + p[7] * h1 + p[8] * h2) / s;
        delta3[0] = k0 * nu;
        delta3[1] = k1 * nu;
        delta3[2] = k2 * nu;
        // A = I - K h
        a[0] = 1.0 - k0 * h0;
        a[1] = -k0 * h1;
        a[2] = -k0 * h2;
        a[3] = -k1 * h0;
        a[4] = 1.0 - k1 * h1;
        a[5] = -k1 * h2;
        a[6] = -k2 * h0;
        a[7] = -k2 * h1;
        a[8] = 1.0 - k2 * h2;
        joseph(p);
        p[0] += k0 * k0 * r;
        p[1] += k0 * k1 * r;
        p[2] += k0 * k2 * r;
        p[3] += k1 * k0 * r;
        p[4] += k1 * k1 * r;
        p[5] += k1 * k2 * r;
        p[6] += k2 * k0 * r;
        p[7] += k2 * k1 * r;
        p[8] += k2 * k2 * r;
        symmetrize(p);
        return nu * nu / s;
    }

    /**
     * Two-row update in Joseph form with rows {@code h} (row-major 2 x 3), measurement covariance {@code r4} (row-major
     * 2 x 2), and innovation {@code (nu0, nu1)}.
     *
     * @return {@code nu^T S^-1 nu}, or NaN (nothing changed) when S is not positive definite
     */
    public double update2(double[] p, double[] h, double[] r4, double nu0, double nu1, double[] delta3) {
        // PH^T (3 x 2)
        double ph00 = p[0] * h[0] + p[1] * h[1] + p[2] * h[2];
        double ph10 = p[3] * h[0] + p[4] * h[1] + p[5] * h[2];
        double ph20 = p[6] * h[0] + p[7] * h[1] + p[8] * h[2];
        double ph01 = p[0] * h[3] + p[1] * h[4] + p[2] * h[5];
        double ph11 = p[3] * h[3] + p[4] * h[4] + p[5] * h[5];
        double ph21 = p[6] * h[3] + p[7] * h[4] + p[8] * h[5];
        double s00 = h[0] * ph00 + h[1] * ph10 + h[2] * ph20 + r4[0];
        double s01 = h[0] * ph01 + h[1] * ph11 + h[2] * ph21 + r4[1];
        double s10 = h[3] * ph00 + h[4] * ph10 + h[5] * ph20 + r4[2];
        double s11 = h[3] * ph01 + h[4] * ph11 + h[5] * ph21 + r4[3];
        s01 = 0.5 * (s01 + s10);
        double det = s00 * s11 - s01 * s01;
        if (!(s00 > 0) || !(det > 0) || Double.isInfinite(det) || Double.isNaN(nu0) || Double.isNaN(nu1)) {
            delta3[0] = 0.0;
            delta3[1] = 0.0;
            delta3[2] = 0.0;
            return Double.NaN;
        }
        double i00 = s11 / det;
        double i01 = -s01 / det;
        double i11 = s00 / det;
        // K = P H^T S^-1 (3 x 2), stored k[2i], k[2i+1]
        k[0] = ph00 * i00 + ph01 * i01;
        k[1] = ph00 * i01 + ph01 * i11;
        k[2] = ph10 * i00 + ph11 * i01;
        k[3] = ph10 * i01 + ph11 * i11;
        k[4] = ph20 * i00 + ph21 * i01;
        k[5] = ph20 * i01 + ph21 * i11;
        delta3[0] = k[0] * nu0 + k[1] * nu1;
        delta3[1] = k[2] * nu0 + k[3] * nu1;
        delta3[2] = k[4] * nu0 + k[5] * nu1;
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                a[3 * i + j] = (i == j ? 1.0 : 0.0) - k[2 * i] * h[j] - k[2 * i + 1] * h[3 + j];
            }
        }
        joseph(p);
        double r01 = 0.5 * (r4[1] + r4[2]);
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                double ki0 = k[2 * i];
                double ki1 = k[2 * i + 1];
                double kj0 = k[2 * j];
                double kj1 = k[2 * j + 1];
                p[3 * i + j] += ki0 * (r4[0] * kj0 + r01 * kj1) + ki1 * (r01 * kj0 + r4[3] * kj1);
            }
        }
        symmetrize(p);
        return nu0 * (i00 * nu0 + i01 * nu1) + nu1 * (i01 * nu0 + i11 * nu1);
    }

    /** {@code p <- A p A^T} with {@code A} in {@link #a}. */
    private void joseph(double[] p) {
        mul(a, p, b);
        mulT(b, a, p);
    }

    /** Raises the diagonal of {@code p} to at least the floors (variances); a raise keeps {@code p} positive. */
    public static void floor(double[] p, double v0, double v1, double v2) {
        if (p[0] < v0) {
            p[0] = v0;
        }
        if (p[4] < v1) {
            p[4] = v1;
        }
        if (p[8] < v2) {
            p[8] = v2;
        }
    }

    // ------------------------------------------------------------------------------------------------ small solves

    /**
     * Solves {@code m x = rhs} for a symmetric positive definite {@code n x n} {@code m} (row-major, n at most 4) by
     * Cholesky. {@code m} and {@code rhs} are read, not changed.
     *
     * @return false (x untouched) when {@code m} is not positive definite
     */
    public boolean cholSolve(double[] m, int n, double[] rhs, double[] x) {
        if (!cholesky(m, n)) {
            return false;
        }
        // forward: L y = rhs
        for (int i = 0; i < n; i++) {
            double s = rhs[i];
            for (int j = 0; j < i; j++) {
                s -= c[4 * i + j] * x[j];
            }
            x[i] = s / c[4 * i + i];
        }
        // back: L^T x = y
        for (int i = n - 1; i >= 0; i--) {
            double s = x[i];
            for (int j = i + 1; j < n; j++) {
                s -= c[4 * j + i] * x[j];
            }
            x[i] = s / c[4 * i + i];
        }
        return true;
    }

    /**
     * The inverse of a symmetric positive definite {@code n x n} {@code m} (row-major, n at most 4) into {@code out}
     * (row-major, stride n).
     *
     * @return false when {@code m} is not positive definite
     */
    public boolean invertSpd(double[] m, int n, double[] out) {
        if (!cholesky(m, n)) {
            return false;
        }
        for (int col = 0; col < n; col++) {
            // solve L L^T x = e_col, column by column, into out[., col]
            for (int i = 0; i < n; i++) {
                double s = i == col ? 1.0 : 0.0;
                for (int j = 0; j < i; j++) {
                    s -= c[4 * i + j] * out[n * j + col];
                }
                out[n * i + col] = s / c[4 * i + i];
            }
            for (int i = n - 1; i >= 0; i--) {
                double s = out[n * i + col];
                for (int j = i + 1; j < n; j++) {
                    s -= c[4 * j + i] * out[n * j + col];
                }
                out[n * i + col] = s / c[4 * i + i];
            }
        }
        return true;
    }

    /** Lower Cholesky factor of {@code m} (stride n) into {@link #c} (stride 4). */
    private boolean cholesky(double[] m, int n) {
        for (int i = 0; i < n; i++) {
            for (int j = 0; j <= i; j++) {
                double s = m[n * i + j];
                for (int q = 0; q < j; q++) {
                    s -= c[4 * i + q] * c[4 * j + q];
                }
                if (i == j) {
                    if (!(s > 0) || Double.isInfinite(s)) {
                        return false;
                    }
                    c[4 * i + i] = Math.sqrt(s);
                } else {
                    c[4 * i + j] = s / c[4 * j + j];
                }
            }
        }
        return true;
    }
}
