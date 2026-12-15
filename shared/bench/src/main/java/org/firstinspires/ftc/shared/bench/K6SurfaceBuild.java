package org.firstinspires.ftc.shared.bench;

/**
 * K6: a 1,000-cell synthetic surface build with RK4 and secant solves (TEST-PLAN.md 8.4 FL-03): for each cell (10
 * distances x 10 heights x 10 spins), a secant solve on the launch speed so a 2D ball with drag and Magnus lift (RK4,
 * 10 ms steps) passes the cell's height at the cell's distance. Synthetic constants; the shape of a shot-surface
 * rebuild, so FL-03's K6 factor scales the laptop rebuild time (reported only).
 */
public final class K6SurfaceBuild implements Kernel {
    static final int ND = 10;
    static final int NH = 10;
    static final int NS = 10;
    static final int CELLS = ND * NH * NS;
    static final double DT = 0.01;
    static final int MAX_STEPS = 400;
    static final int SECANT_ITERS = 8;
    static final double G = 9.81;
    static final double K_DRAG = 0.02;
    static final double K_MAGNUS = 0.004;
    static final double ELEV = 0.8;

    private double[] surface;
    private double cosE;
    private double sinE;

    @Override
    public String id() {
        return "K6";
    }

    @Override
    public void setup() {
        surface = new double[CELLS];
        cosE = StrictMath.cos(ELEV);
        sinE = StrictMath.sin(ELEV);
    }

    @Override
    public long call(int i) {
        double spinScale = 1 + 0.01 * (i % 10);
        long sum = 0;
        int cell = 0;
        for (int d = 0; d < ND; d++) {
            double dist = 1 + 0.3 * d;
            for (int h = 0; h < NH; h++) {
                double height = 0.5 + 0.1 * h;
                for (int s = 0; s < NS; s++) {
                    double spin = spinScale * (10 + 3 * s);
                    double v = solve(dist, height, spin);
                    surface[cell++] = v;
                    sum += Double.doubleToLongBits(v);
                }
            }
        }
        return sum;
    }

    /** Secant on the launch speed so the height at {@code dist} equals {@code height}. */
    private double solve(double dist, double height, double spin) {
        double v0 = 4;
        double v1 = 9;
        double e0 = heightAt(v0, dist, spin) - height;
        double e1 = heightAt(v1, dist, spin) - height;
        for (int k = 0; k < SECANT_ITERS; k++) {
            double den = e1 - e0;
            if (den == 0) {
                break;
            }
            double v2 = v1 - e1 * (v1 - v0) / den;
            if (v2 < 1) {
                v2 = 1;
            } else if (v2 > 20) {
                v2 = 20;
            }
            v0 = v1;
            e0 = e1;
            v1 = v2;
            e1 = heightAt(v1, dist, spin) - height;
            if (Math.abs(e1) < 1e-6) {
                break;
            }
        }
        return v1;
    }

    /** The ball's height where x first reaches {@code dist} (linear between steps); the last height if it never does. */
    private double heightAt(double speed, double dist, double spin) {
        double x = 0;
        double z = 0.3;
        double vx = speed * cosE;
        double vz = speed * sinE;
        for (int n = 0; n < MAX_STEPS; n++) {
            double px = x;
            double pz = z;
            // RK4 on (x, z, vx, vz)
            double a1x = ax(vx, vz, spin);
            double a1z = az(vx, vz, spin);
            double v2x = vx + 0.5 * DT * a1x;
            double v2z = vz + 0.5 * DT * a1z;
            double a2x = ax(v2x, v2z, spin);
            double a2z = az(v2x, v2z, spin);
            double v3x = vx + 0.5 * DT * a2x;
            double v3z = vz + 0.5 * DT * a2z;
            double a3x = ax(v3x, v3z, spin);
            double a3z = az(v3x, v3z, spin);
            double v4x = vx + DT * a3x;
            double v4z = vz + DT * a3z;
            double a4x = ax(v4x, v4z, spin);
            double a4z = az(v4x, v4z, spin);
            x += DT / 6 * (vx + 2 * v2x + 2 * v3x + v4x);
            z += DT / 6 * (vz + 2 * v2z + 2 * v3z + v4z);
            vx += DT / 6 * (a1x + 2 * a2x + 2 * a3x + a4x);
            vz += DT / 6 * (a1z + 2 * a2z + 2 * a3z + a4z);
            if (x >= dist) {
                double f = (dist - px) / (x - px);
                return pz + f * (z - pz);
            }
        }
        return z;
    }

    private static double ax(double vx, double vz, double spin) {
        double v = Math.sqrt(vx * vx + vz * vz);
        return -K_DRAG * v * vx - K_MAGNUS * spin * vz;
    }

    private static double az(double vx, double vz, double spin) {
        double v = Math.sqrt(vx * vx + vz * vz);
        return -G - K_DRAG * v * vz + K_MAGNUS * spin * vx;
    }

    @Override
    public int callsPerRun() {
        return 4;
    }

    @Override
    public int warmupCalls() {
        return 2;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K6;
    }
}
