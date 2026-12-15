package org.firstinspires.ftc.shared.bench;

/**
 * K2: one 3-state filter predict and update (x, y, heading; TEST-PLAN.md 8.4 FL-03): a unicycle predict with its
 * Jacobian, {@code P = F P F^T + Q}, then a full-state measurement update with a 3 x 3 inverse. Synthetic noise values.
 */
public final class K2Filter3 implements Kernel {
    static final double DT = 0.01;
    static final double Q = 1e-4;
    static final double R = 4e-4;

    private double[] x;
    private double[] p;
    private double[] f;
    private double[] fp;
    private double[] sInv;
    private double[] k;
    private double[] tmp;

    @Override
    public String id() {
        return "K2";
    }

    @Override
    public void setup() {
        x = new double[3];
        p = new double[9];
        f = new double[9];
        fp = new double[9];
        sInv = new double[9];
        k = new double[9];
        tmp = new double[9];
    }

    @Override
    public long call(int i) {
        x[0] = 1 + 0.001 * (i & 255);
        x[1] = 2 - 0.001 * ((i >> 8) & 255);
        x[2] = 0.01 * (i % 628) - 3.14;
        for (int j = 0; j < 9; j++) {
            p[j] = j % 4 == 0 ? 0.01 : 0.001;
        }
        double v = 1.5;
        double w = 0.5;
        double c = StrictMath.cos(x[2]);
        double s = StrictMath.sin(x[2]);
        // predict
        x[0] += v * DT * c;
        x[1] += v * DT * s;
        x[2] += w * DT;
        f[0] = 1;
        f[1] = 0;
        f[2] = -v * DT * s;
        f[3] = 0;
        f[4] = 1;
        f[5] = v * DT * c;
        f[6] = 0;
        f[7] = 0;
        f[8] = 1;
        mul(f, p, fp);
        mulT(fp, f, p);
        p[0] += Q;
        p[4] += Q;
        p[8] += Q;
        // update with z = x + a small synthetic offset (H = I)
        double z0 = x[0] + 0.002;
        double z1 = x[1] - 0.003;
        double z2 = x[2] + 0.001;
        for (int j = 0; j < 9; j++) {
            tmp[j] = p[j] + (j % 4 == 0 ? R : 0);
        }
        invert(tmp, sInv);
        mul(p, sInv, k);
        double y0 = z0 - x[0];
        double y1 = z1 - x[1];
        double y2 = z2 - x[2];
        x[0] += k[0] * y0 + k[1] * y1 + k[2] * y2;
        x[1] += k[3] * y0 + k[4] * y1 + k[5] * y2;
        x[2] += k[6] * y0 + k[7] * y1 + k[8] * y2;
        for (int j = 0; j < 9; j++) {
            tmp[j] = (j % 4 == 0 ? 1 : 0) - k[j];
        }
        mul(tmp, p, fp);
        System.arraycopy(fp, 0, p, 0, 9);
        return Double.doubleToLongBits(x[0] + x[1] + x[2]) ^ Double.doubleToLongBits(p[0] + p[4] + p[8]);
    }

    /** c = a b (3 x 3, row major). */
    private static void mul(double[] a, double[] b, double[] c) {
        for (int r = 0; r < 3; r++) {
            for (int col = 0; col < 3; col++) {
                c[3 * r + col] = a[3 * r] * b[col] + a[3 * r + 1] * b[3 + col] + a[3 * r + 2] * b[6 + col];
            }
        }
    }

    /** c = a b^T. */
    private static void mulT(double[] a, double[] b, double[] c) {
        for (int r = 0; r < 3; r++) {
            for (int col = 0; col < 3; col++) {
                c[3 * r + col] = a[3 * r] * b[3 * col] + a[3 * r + 1] * b[3 * col + 1] + a[3 * r + 2] * b[3 * col + 2];
            }
        }
    }

    private static void invert(double[] m, double[] out) {
        double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], k = m[8];
        double c00 = e * k - f * h;
        double c01 = -(d * k - f * g);
        double c02 = d * h - e * g;
        double det = a * c00 + b * c01 + c * c02;
        double inv = 1 / det;
        out[0] = c00 * inv;
        out[1] = -(b * k - c * h) * inv;
        out[2] = (b * f - c * e) * inv;
        out[3] = c01 * inv;
        out[4] = (a * k - c * g) * inv;
        out[5] = -(a * f - c * d) * inv;
        out[6] = c02 * inv;
        out[7] = -(a * h - b * g) * inv;
        out[8] = (a * e - b * d) * inv;
    }

    @Override
    public int callsPerRun() {
        return 1_200_000;
    }

    @Override
    public int warmupCalls() {
        return 600_000;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K2;
    }
}
