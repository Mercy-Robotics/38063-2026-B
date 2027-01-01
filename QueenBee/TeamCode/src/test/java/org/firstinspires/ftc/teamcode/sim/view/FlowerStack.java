package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.SimTruth;

/**
 * The POLLEN inside one FLOWER: spheres under gravity against each other, the tile (or the shovel bed), and the rings and
 * pipes measured on the official field model. The tube is wider than a ball, so a stack leans from side to side.
 */
final class FlowerStack {
    static final int MAX = 8;
    static final double STEP_S = 0.002;
    private static final double R = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;

    final double axisX;
    final double axisY;
    final double[] x = new double[MAX];
    final double[] y = new double[MAX];
    final double[] z = new double[MAX];
    private final double[] vx = new double[MAX];
    private final double[] vy = new double[MAX];
    private final double[] vz = new double[MAX];
    private final double[] px = new double[MAX];
    private final double[] py = new double[MAX];
    private final double[] pz = new double[MAX];
    int n;

    FlowerStack(double axisX, double axisY, int seed, int count) {
        this.axisX = axisX;
        this.axisY = axisY;
        for (int i = 0; i < count; i++) {
            double a = 2.1 * seed + 2.6 * i;
            x[i] = 0.004 * StrictMath.cos(a);
            y[i] = 0.004 * StrictMath.sin(a);
            z[i] = R + 2.05 * R * i;
        }
        n = count;
        for (int k = 0; k < 2500; k++) {
            step(0.0);
        }
    }

    /** The lowest ball leaves by the retrieval opening; the rest fall. */
    void takeBottom() {
        n--;
        for (int i = 0; i < n; i++) {
            x[i] = x[i + 1];
            y[i] = y[i + 1];
            z[i] = z[i + 1];
            vx[i] = vx[i + 1];
            vy[i] = vy[i + 1];
            vz[i] = vz[i + 1];
        }
    }

    void advance(double dt, double floor) {
        for (double t = 0.0; t < dt; t += STEP_S) {
            step(floor);
        }
    }

    private void step(double floor) {
        for (int i = 0; i < n; i++) {
            px[i] = x[i];
            py[i] = y[i];
            pz[i] = z[i];
            vz[i] -= 9.80665 * STEP_S;
            x[i] += vx[i] * STEP_S;
            y[i] += vy[i] * STEP_S;
            z[i] += vz[i] * STEP_S;
        }
        for (int pass = 0; pass < 12; pass++) {
            for (int i = 0; i < n; i++) {
                z[i] = Math.max(z[i], floor + R);
                double lim = limit(z[i]);
                double d = StrictMath.hypot(x[i], y[i]);
                if (d > lim) {
                    x[i] *= lim / d;
                    y[i] *= lim / d;
                }
                if (i + 1 < n) {
                    double dx = x[i + 1] - x[i];
                    double dy = y[i + 1] - y[i];
                    double dz = z[i + 1] - z[i];
                    double g = StrictMath.sqrt(dx * dx + dy * dy + dz * dz);
                    if (g < 2.0 * R && g > 1e-9) {
                        double c = 0.5 * (2.0 * R - g) / g;
                        x[i] -= c * dx;
                        y[i] -= c * dy;
                        z[i] -= c * dz;
                        x[i + 1] += c * dx;
                        y[i + 1] += c * dy;
                        z[i + 1] += c * dz;
                    }
                }
            }
        }
        for (int i = 0; i < n; i++) {
            vx[i] = 0.995 * (x[i] - px[i]) / STEP_S;
            vy[i] = 0.995 * (y[i] - py[i]) / STEP_S;
            vz[i] = (z[i] - pz[i]) / STEP_S;
        }
    }

    /** How far a ball center at height {@code h} may sit from the axis: every ring it spans, and the tube. */
    private static double limit(double h) {
        double lim = SimTruth.TUBE_R - R;
        lim = Math.min(lim, ring(h, SimTruth.MID_LO_Z, SimTruth.MID_HI_Z, SimTruth.MID_R));
        return Math.max(0.0, Math.min(lim, ring(h, 0.0, FieldConfig.FLOWER_BASE_PLATE_TOP_M, SimTruth.LOW_R)));
    }

    private static double ring(double h, double lo, double hi, double ringR) {
        double dz = h > hi ? h - hi : h < lo ? lo - h : 0.0;
        return dz >= R ? 1.0 : ringR - StrictMath.sqrt(R * R - dz * dz);
    }
}
