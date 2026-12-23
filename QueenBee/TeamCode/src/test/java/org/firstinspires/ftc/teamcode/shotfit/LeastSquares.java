package org.firstinspires.ftc.teamcode.shotfit;

import java.util.Arrays;
import java.util.List;

final class LeastSquares {
    private LeastSquares() {
    }

    /** Solves a x = b by Gaussian elimination with partial pivoting (overwrites a); null if singular. */
    static double[] solve(double[][] a, double[] b) {
        int n = b.length;
        double[] x = b.clone();
        for (int c = 0; c < n; c++) {
            int piv = c;
            for (int r = c + 1; r < n; r++) {
                if (Math.abs(a[r][c]) > Math.abs(a[piv][c])) {
                    piv = r;
                }
            }
            if (Math.abs(a[piv][c]) < 1e-300) {
                return null;
            }
            double[] t = a[c];
            a[c] = a[piv];
            a[piv] = t;
            double tb = x[c];
            x[c] = x[piv];
            x[piv] = tb;
            for (int r = c + 1; r < n; r++) {
                double f = a[r][c] / a[c][c];
                if (f != 0.0) {
                    for (int j = c; j < n; j++) {
                        a[r][j] -= f * a[c][j];
                    }
                    x[r] -= f * x[c];
                }
            }
        }
        for (int r = n - 1; r >= 0; r--) {
            double s = x[r];
            for (int j = r + 1; j < n; j++) {
                s -= a[r][j] * x[j];
            }
            x[r] = s / a[r][r];
        }
        return x;
    }

    /** Leaves a unchanged; null if singular. */
    static double[][] invert(double[][] a) {
        int n = a.length;
        double[][] inv = new double[n][n];
        for (int c = 0; c < n; c++) {
            double[][] aa = new double[n][];
            for (int j = 0; j < n; j++) {
                aa[j] = a[j].clone();
            }
            double[] e = new double[n];
            e[c] = 1.0;
            double[] col = solve(aa, e);
            if (col == null) {
                return null;
            }
            for (int r = 0; r < n; r++) {
                inv[r][c] = col[r];
            }
        }
        return inv;
    }

    /** Weighted least squares on the first k columns; cov gets (X^T W X)^-1. */
    static double[] weighted(List<double[]> rows, List<Double> y, List<Double> w, int k, double[][] cov) {
        double[][] a = new double[k][k];
        double[] b = new double[k];
        for (int i = 0; i < rows.size(); i++) {
            double[] row = rows.get(i);
            double wi = w.get(i);
            for (int r = 0; r < k; r++) {
                for (int c = 0; c < k; c++) {
                    a[r][c] += wi * row[r] * row[c];
                }
                b[r] += wi * row[r] * y.get(i);
            }
        }
        double[][] inv = invert(a);
        if (inv == null) {
            double[] nan = new double[k];
            Arrays.fill(nan, Double.NaN);
            return nan;
        }
        for (int r = 0; r < k; r++) {
            System.arraycopy(inv[r], 0, cov[r], 0, k);
        }
        double[] x = new double[k];
        for (int r = 0; r < k; r++) {
            for (int c = 0; c < k; c++) {
                x[r] += inv[r][c] * b[c];
            }
        }
        return x;
    }
}
