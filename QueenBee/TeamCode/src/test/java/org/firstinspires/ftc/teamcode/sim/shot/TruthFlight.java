package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.sim.SimTruth;

/**
 * RK4 ball flight on a 9-number state in the field frame F (SI), with drag, Magnus lift, buoyancy, and spin decay:
 * <pre> dv/dt = -g_eff z_hat - k Cd |v| v + k CL(S) |v| (w_hat x v),   k = rho A / (2 m) dw/dt = -w / tau_w </pre> The
 * robot's {@code FlightModel} equations in a separate integrator, because the truth must keep flying through contacts
 * and must never use the robot's fitted coefficients. Only basic arithmetic and {@code sqrt}, so a seed is
 * bit-identical everywhere. Nothing allocates after construction.
 */
public final class TruthFlight {
    public static final double STEP_S = 0.0005;

    /** The step of {@link #flyToHeightDescending} and {@link #flyToPlane}. */
    public double stepS = STEP_S;

    /** x, y, z, vx, vy, vz, wx, wy, wz (m, m/s, rad/s). */
    public final double[] s = new double[9];
    /** Since release (s). */
    public double tS;

    private double radiusM;
    private double massKg;
    private double inertiaFactor;
    private double kDrag;     // k * Cd
    private double kLift;     // k * clScale
    private double k;         // rho A / (2 m)
    private double gEff;
    private double invTauW;   // 0 = no decay
    private double liftBack = Double.NaN;   // k * the caps of the real balls' lift; NaN = the robot's law
    private double liftTop;

    private final double[] k1 = new double[9];
    private final double[] k2 = new double[9];
    private final double[] k3 = new double[9];
    private final double[] k4 = new double[9];
    private final double[] tmp = new double[9];

    /**
     * {@code inertiaFactor} is I / (m r^2), for the contact law only. {@code spinDecayTauS} of 0 or less means no
     * decay.
     */
    public TruthFlight ball(double massKg, double diameterM, double cd, double clScale, double spinDecayTauS,
                            double inertiaFactor, double rhoKgM3, double gMps2) {
        this.massKg = massKg;
        this.radiusM = 0.5 * diameterM;
        this.inertiaFactor = inertiaFactor;
        double area = StrictMath.PI * radiusM * radiusM;
        this.k = rhoKgM3 * area / (2.0 * massKg);
        this.kDrag = k * cd;
        this.kLift = k * clScale;
        this.liftBack = Double.NaN;
        // a ball full of holes: the air inside moves with it, which slows its fall as much as floating would
        double vol = 4.0 / 3.0 * StrictMath.PI * radiusM * radiusM * radiusM;
        this.gEff = gMps2 * (1.0 - rhoKgM3 * vol / massKg);
        this.invTauW = spinDecayTauS > 0.0 ? 1.0 / spinDecayTauS : 0.0;
        return this;
    }

    public TruthFlight ball(ShotTruthWorld.Ball b, double rhoKgM3, double gMps2) {
        ball(b.massKg, b.diameterM, b.cd, b.clScale, b.spinDecayTauS, b.inertiaFactor, rhoKgM3, gMps2);
        liftBack = k * b.clBack;
        liftTop = k * b.clTop;
        return this;
    }

    /** Also resets the clock. */
    public TruthFlight launch(double x, double y, double z, double vx, double vy, double vz,
                              double wx, double wy, double wz) {
        s[0] = x;
        s[1] = y;
        s[2] = z;
        s[3] = vx;
        s[4] = vy;
        s[5] = vz;
        s[6] = wx;
        s[7] = wy;
        s[8] = wz;
        tS = 0.0;
        return this;
    }

    public double radiusM() {
        return radiusM;
    }

    public double massKg() {
        return massKg;
    }

    public double inertiaFactor() {
        return inertiaFactor;
    }

    /** Speed lost to the air per meter, as a share of the speed (1/m). */
    public double dragPerM() {
        return kDrag;
    }

    /** After buoyancy (m/s^2). */
    public double gEff() {
        return gEff;
    }

    public double speed() {
        return Math.sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
    }

    public void save(double[] out) {
        System.arraycopy(s, 0, out, 0, 9);
    }

    /** Restores a state; time is the caller's. */
    public void restore(double[] in) {
        System.arraycopy(in, 0, s, 0, 9);
    }

    public void step(double h) {
        deriv(s, k1);
        for (int i = 0; i < 9; i++) {
            tmp[i] = s[i] + 0.5 * h * k1[i];
        }
        deriv(tmp, k2);
        for (int i = 0; i < 9; i++) {
            tmp[i] = s[i] + 0.5 * h * k2[i];
        }
        deriv(tmp, k3);
        for (int i = 0; i < 9; i++) {
            tmp[i] = s[i] + h * k3[i];
        }
        deriv(tmp, k4);
        for (int i = 0; i < 9; i++) {
            s[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        tS += h;
    }

    /** The lift curve, before clScale. */
    public static double liftCurve(double spinRatio) {
        return spinRatio < 0.1 ? 1.5 * spinRatio : 0.09 + 0.6 * spinRatio;
    }

    void deriv(double[] in, double[] out) {
        double vx = in[3];
        double vy = in[4];
        double vz = in[5];
        double wx = in[6];
        double wy = in[7];
        double wz = in[8];
        double v = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double ax = -kDrag * v * vx;
        double ay = -kDrag * v * vy;
        double az = -gEff - kDrag * v * vz;
        double w = Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (!Double.isNaN(liftBack) && w > 0.0 && v > 0.0) {
            double lx = wy * vz - wz * vy;
            double ly = wz * vx - wx * vz;
            double lz = wx * vy - wy * vx;
            double l = Math.sqrt(lx * lx + ly * ly + lz * lz);
            if (l > 0.0) {
                double up = lz / l;                      // 1 = backspin, -1 = topspin, 0 = sidespin
                double cap = 0.5 * (liftBack * (1.0 + up) + liftTop * (1.0 - up));
                double c = Math.min(k * SimTruth.LIFT_SLOPE * radiusM * w / v, cap) * v / w;
                ax += c * lx;
                ay += c * ly;
                az += c * lz;
            }
        } else if (kLift != 0.0 && w > 0.0 && v > 0.0) {
            double cl = liftCurve(radiusM * w / v);
            double c = kLift * cl * v / w;               // k CL |v| times (w x v) / |w|
            ax += c * (wy * vz - wz * vy);
            ay += c * (wz * vx - wx * vz);
            az += c * (wx * vy - wy * vx);
        }
        out[0] = vx;
        out[1] = vy;
        out[2] = vz;
        out[3] = ax;
        out[4] = ay;
        out[5] = az;
        out[6] = -invTauW * wx;
        out[7] = -invTauW * wy;
        out[8] = -invTauW * wz;
    }

    /**
     * Flies without contacts until the ball passes down through {@code zPlane} or {@code maxS} passes. {@code out} is
     * x, y, t, vx, vy, vz at the crossing. False if it never crossed.
     */
    public boolean flyToHeightDescending(double zPlane, double maxS, double[] out6) {
        double[] a = tmp9a;
        double[] da = tmp9b;
        while (tS < maxS) {
            save(a);
            deriv(a, da);
            double t0 = tS;
            step(stepS);
            if (s[5] < 0.0 && a[2] >= zPlane && s[2] < zPlane) {
                deriv(s, k1);
                hermiteCross(a, da, s, k1, stepS, 2, zPlane, 1.0, out6);
                out6[2] += t0;
                return true;
            }
            if (s[2] < -1.0) {
                return false;
            }
        }
        return false;
    }

    /** Flies until {@code (p - c) . n} turns non-positive. {@code out} is x, y, z, t, vx, vy, vz. */
    public boolean flyToPlane(double cx, double cy, double cz, double nx, double ny, double nz, double maxS,
                              double[] out7) {
        double[] a = tmp9a;
        double[] da = tmp9b;
        double dPrev = (s[0] - cx) * nx + (s[1] - cy) * ny + (s[2] - cz) * nz;
        while (tS < maxS) {
            save(a);
            deriv(a, da);
            double t0 = tS;
            step(stepS);
            double d = (s[0] - cx) * nx + (s[1] - cy) * ny + (s[2] - cz) * nz;
            if (dPrev > 0.0 && d <= 0.0) {
                deriv(s, k1);
                planeCross(a, da, s, k1, stepS, cx, cy, cz, nx, ny, nz, out7);
                out7[3] += t0;
                return true;
            }
            dPrev = d;
            if (s[2] < -1.0) {
                return false;
            }
        }
        return false;
    }

    private final double[] tmp9a = new double[9];
    private final double[] tmp9b = new double[9];
    private final double[] hp = new double[3];
    private final double[] hv = new double[3];

    /** At fraction u of a step of length h. */
    private void hermite(double[] a, double[] da, double[] b, double[] db, double h, double u) {
        double u2 = u * u;
        double u3 = u2 * u;
        double h00 = 2 * u3 - 3 * u2 + 1;
        double h10 = u3 - 2 * u2 + u;
        double h01 = -2 * u3 + 3 * u2;
        double h11 = u3 - u2;
        double d00 = 6 * u2 - 6 * u;
        double d10 = 3 * u2 - 4 * u + 1;
        double d01 = -6 * u2 + 6 * u;
        double d11 = 3 * u2 - 2 * u;
        for (int i = 0; i < 3; i++) {
            hp[i] = h00 * a[i] + h10 * h * da[i] + h01 * b[i] + h11 * h * db[i];
            hv[i] = (d00 * a[i] + d10 * h * da[i] + d01 * b[i] + d11 * h * db[i]) / h;
        }
    }

    private void hermiteCross(double[] a, double[] da, double[] b, double[] db, double h, int axis, double level,
                              double sign, double[] out6) {
        double u0 = 0.0;
        double f0 = sign * (a[axis] - level);
        double u1 = 1.0;
        double f1 = sign * (b[axis] - level);
        double u = f0 / (f0 - f1);
        for (int it = 0; it < 3; it++) {
            hermite(a, da, b, db, h, u);
            double f = sign * (hp[axis] - level);
            if (f == 0.0) {
                break;
            }
            if ((f > 0) == (f0 > 0)) {
                u0 = u;
                f0 = f;
            } else {
                u1 = u;
                f1 = f;
            }
            u = u0 + (u1 - u0) * f0 / (f0 - f1);
        }
        hermite(a, da, b, db, h, u);
        out6[0] = hp[0];
        out6[1] = hp[1];
        out6[2] = u * h;
        out6[3] = hv[0];
        out6[4] = hv[1];
        out6[5] = hv[2];
    }

    private void planeCross(double[] a, double[] da, double[] b, double[] db, double h, double cx, double cy,
                            double cz, double nx, double ny, double nz, double[] out7) {
        double u0 = 0.0;
        double f0 = (a[0] - cx) * nx + (a[1] - cy) * ny + (a[2] - cz) * nz;
        double u1 = 1.0;
        double f1 = (b[0] - cx) * nx + (b[1] - cy) * ny + (b[2] - cz) * nz;
        double u = f0 / (f0 - f1);
        for (int it = 0; it < 3; it++) {
            hermite(a, da, b, db, h, u);
            double f = (hp[0] - cx) * nx + (hp[1] - cy) * ny + (hp[2] - cz) * nz;
            if (f == 0.0) {
                break;
            }
            if ((f > 0) == (f0 > 0)) {
                u0 = u;
                f0 = f;
            } else {
                u1 = u;
                f1 = f;
            }
            u = u0 + (u1 - u0) * f0 / (f0 - f1);
        }
        hermite(a, da, b, db, h, u);
        out7[0] = hp[0];
        out7[1] = hp[1];
        out7[2] = hp[2];
        out7[3] = u * h;
        out7[4] = hv[0];
        out7[5] = hv[1];
        out7[6] = hv[2];
    }
}
