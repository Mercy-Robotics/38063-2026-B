package org.firstinspires.ftc.shared.bench;

/**
 * K1: 500 RK4 steps of a ball in flight with drag and Magnus lift (TEST-PLAN.md 8.4 FL-03). Synthetic ball constants,
 * not team measurements: the point is the arithmetic, the same on the hub and the laptop.
 */
public final class K1Rk4Flight implements Kernel {
    static final int STEPS = 500;
    static final double DT = 0.002;
    static final double G = 9.81;
    /** Synthetic drag factor (1/m) and Magnus factor (1/rad). */
    static final double K_DRAG = 0.02;
    static final double K_MAGNUS = 0.005;

    private double[] s;
    private double[] k1;
    private double[] k2;
    private double[] k3;
    private double[] k4;
    private double[] tmp;
    private double wx;
    private double wy;
    private double wz;

    @Override
    public String id() {
        return "K1";
    }

    @Override
    public void setup() {
        s = new double[6];
        k1 = new double[6];
        k2 = new double[6];
        k3 = new double[6];
        k4 = new double[6];
        tmp = new double[6];
    }

    @Override
    public long call(int i) {
        double speed = 6 + 0.25 * (i & 15);
        double elev = 0.3 + 0.05 * ((i >> 4) & 7);
        double az = 0.1 * ((i >> 7) & 3);
        double ce = StrictMath.cos(elev);
        s[0] = 0;
        s[1] = 0;
        s[2] = 0.3;
        s[3] = speed * ce * StrictMath.cos(az);
        s[4] = speed * ce * StrictMath.sin(az);
        s[5] = speed * StrictMath.sin(elev);
        double spin = 20 + (i % 5);
        wx = 0;
        wy = -spin;
        wz = 0.1 * spin;
        for (int n = 0; n < STEPS; n++) {
            step();
        }
        return Double.doubleToLongBits(s[0]) * 31 + Double.doubleToLongBits(s[2]) * 7 + Double.doubleToLongBits(s[4]);
    }

    private void step() {
        deriv(s, k1);
        for (int j = 0; j < 6; j++) {
            tmp[j] = s[j] + 0.5 * DT * k1[j];
        }
        deriv(tmp, k2);
        for (int j = 0; j < 6; j++) {
            tmp[j] = s[j] + 0.5 * DT * k2[j];
        }
        deriv(tmp, k3);
        for (int j = 0; j < 6; j++) {
            tmp[j] = s[j] + DT * k3[j];
        }
        deriv(tmp, k4);
        for (int j = 0; j < 6; j++) {
            s[j] += DT / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
        }
    }

    private void deriv(double[] x, double[] d) {
        double vx = x[3];
        double vy = x[4];
        double vz = x[5];
        double v = Math.sqrt(vx * vx + vy * vy + vz * vz);
        d[0] = vx;
        d[1] = vy;
        d[2] = vz;
        d[3] = -K_DRAG * v * vx + K_MAGNUS * (wy * vz - wz * vy);
        d[4] = -K_DRAG * v * vy + K_MAGNUS * (wz * vx - wx * vz);
        d[5] = -G - K_DRAG * v * vz + K_MAGNUS * (wx * vy - wy * vx);
    }

    @Override
    public int callsPerRun() {
        return 4000;
    }

    @Override
    public int warmupCalls() {
        return 2000;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K1;
    }
}
