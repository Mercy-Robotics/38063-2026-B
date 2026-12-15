package org.firstinspires.ftc.shared.bench;

/**
 * K3: a golden-section search of 20 bilinear lookups on a synthetic 69 x 3 x 131 surface (TEST-PLAN.md 8.4 FL-03): the
 * shape of a shot-surface query (a minimum along one axis of one slice at a fractional point of another).
 */
public final class K3SurfaceLookup implements Kernel {
    static final int NA = 69;
    static final int NB = 3;
    static final int NC = 131;
    /** Lookups per call: 2 to start the bracket, then one per narrowing step. */
    static final int LOOKUPS = 20;

    /** The golden-section ratio, (sqrt 5 - 1) / 2. */
    static final double GOLDEN = (Math.sqrt(5) - 1) / 2;

    private double[] surface;

    @Override
    public String id() {
        return "K3";
    }

    @Override
    public void setup() {
        surface = new double[NA * NB * NC];
        for (int a = 0; a < NA; a++) {
            for (int b = 0; b < NB; b++) {
                for (int c = 0; c < NC; c++) {
                    double a0 = 20 + 0.2 * c + 3 * b;
                    double d = a - a0;
                    surface[(a * NB + b) * NC + c] = d * d * 0.01 + 0.002 * c + 0.5 * b;
                }
            }
        }
    }

    /** Bilinear lookup in slice {@code b} at fractional (a, c). */
    double lookup(int b, double a, double c) {
        int a0 = (int) a;
        if (a0 >= NA - 1) {
            a0 = NA - 2;
        }
        int c0 = (int) c;
        if (c0 >= NC - 1) {
            c0 = NC - 2;
        }
        double fa = a - a0;
        double fc = c - c0;
        double v00 = surface[(a0 * NB + b) * NC + c0];
        double v01 = surface[(a0 * NB + b) * NC + c0 + 1];
        double v10 = surface[((a0 + 1) * NB + b) * NC + c0];
        double v11 = surface[((a0 + 1) * NB + b) * NC + c0 + 1];
        return (v00 * (1 - fc) + v01 * fc) * (1 - fa) + (v10 * (1 - fc) + v11 * fc) * fa;
    }

    @Override
    public long call(int i) {
        int b = i % NB;
        double c = (i * 7) % (NC - 1) + 0.5;
        double g = GOLDEN;
        double lo = 0;
        double hi = NA - 1;
        double x1 = hi - g * (hi - lo);
        double x2 = lo + g * (hi - lo);
        double f1 = lookup(b, x1, c);
        double f2 = lookup(b, x2, c);
        for (int n = 2; n < LOOKUPS; n++) {
            if (f1 < f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - g * (hi - lo);
                f1 = lookup(b, x1, c);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + g * (hi - lo);
                f2 = lookup(b, x2, c);
            }
        }
        return Double.doubleToLongBits((lo + hi) / 2) + Double.doubleToLongBits(Math.min(f1, f2));
    }

    @Override
    public int callsPerRun() {
        return 1_500_000;
    }

    @Override
    public int warmupCalls() {
        return 750_000;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K3;
    }
}
