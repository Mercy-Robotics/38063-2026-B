package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * The ball's flight in still air: fixed-step RK4 on position and velocity, with drag, Magnus lift, and buoyancy. SI,
 * frame F. The spin keeps its axis and only decays. The step path uses only basic arithmetic and square roots, so equal
 * inputs give bit-identical runs on any JVM. No allocation after construction.
 */
public final class FlightModel {
    public static final int DEFAULT_MAX_STEPS = 250;

    private static final int HIST = 7; // t, px, py, pz, vx, vy, vz

    private final int maxSteps;
    private final double[] hist;
    private boolean recordHistory = true;
    private boolean stopBelowFloor = true;

    private BallSpec ball;
    private AirSpec air;
    private final double h;
    private double kCd;
    private double kL;
    private double gEff;
    private double radius;
    private double clScale;
    private double clConst = Double.NaN;
    private boolean buoyancy = true;
    private double decayHalf = 1.0;
    private double decayFull = 1.0;

    private final double[] s = new double[6];
    private double t;
    private int steps;
    private int histCount;
    private double wUx;
    private double wUy;
    private double wUz;
    private double wMag;

    private final double[] k1 = new double[6];
    private final double[] k2 = new double[6];
    private final double[] k3 = new double[6];
    private final double[] k4 = new double[6];
    private final double[] tmp = new double[6];
    private final double[] prev = new double[6];

    private double endT;
    private boolean endCrossed;

    public FlightModel(BallSpec ball, AirSpec air, double stepS) {
        this(ball, air, stepS, DEFAULT_MAX_STEPS);
    }

    /** {@code maxSteps} caps each run and sizes the step history. */
    public FlightModel(BallSpec ball, AirSpec air, double stepS, int maxSteps) {
        if (!(stepS > 0.0) || maxSteps < 1) {
            throw new IllegalArgumentException("FlightModel: step and cap must be positive");
        }
        this.maxSteps = maxSteps;
        this.hist = new double[(maxSteps + 2) * HIST];
        this.ball = ball;
        this.air = air;
        this.h = stepS;
        recompute();
    }

    /** No allocation. */
    public void setBall(BallSpec b, AirSpec a) {
        ball = b;
        air = a;
        recompute();
    }

    /** Test hook: a constant lift coefficient; NaN = the curve. */
    public void setConstantCl(double cl) {
        clConst = cl;
    }

    /** Test hook: false leaves buoyancy out. */
    public void setBuoyancy(boolean on) {
        buoyancy = on;
        recompute();
    }

    /** False lets a run go below z = 0 (the surface builder's negative heights). */
    public void setStopBelowFloor(boolean on) {
        stopBelowFloor = on;
    }

    /** False keeps no step history, so {@link #sampleArc} has only the start. */
    public void setRecordHistory(boolean on) {
        recordHistory = on;
    }

    private void recompute() {
        double k = ball.k(air);
        kCd = k * ball.cd;
        kL = k;
        gEff = buoyancy ? ball.gEff(air) : air.gMps2;
        radius = ball.radiusM;
        clScale = ball.clScale;
        if (ball.spinDecayTauS > 0.0) {
            decayHalf = StrictMath.exp(-0.5 * h / ball.spinDecayTauS);
            decayFull = decayHalf * decayHalf;
        } else {
            decayHalf = 1.0;
            decayFull = 1.0;
        }
    }

    public BallSpec ball() {
        return ball;
    }

    public AirSpec air() {
        return air;
    }

    /** Gravity less buoyancy. */
    public double gEff() {
        return gEff;
    }

    public void setLaunch(Vec3 p0, Vec3 v0, Vec3 spin0) {
        setLaunch(p0.x, p0.y, p0.z, v0.x, v0.y, v0.z, spin0.x, spin0.y, spin0.z);
    }

    /** Spin in rad/s, frame F. */
    public void setLaunch(double px, double py, double pz, double vx, double vy, double vz, double wx, double wy,
                          double wz) {
        s[0] = px;
        s[1] = py;
        s[2] = pz;
        s[3] = vx;
        s[4] = vy;
        s[5] = vz;
        double w = Math.sqrt(wx * wx + wy * wy + wz * wz);
        wMag = w;
        if (w > 0.0) {
            wUx = wx / w;
            wUy = wy / w;
            wUz = wz / w;
        } else {
            wUx = 0.0;
            wUy = 0.0;
            wUz = 0.0;
        }
        t = 0.0;
        steps = 0;
        histCount = 0;
        endT = 0.0;
        endCrossed = false;
        record();
    }

    public void step() {
        double w0 = wMag;
        double wHalf = w0 * decayHalf;
        double w1 = w0 * decayFull;
        double hh = 0.5 * h;
        deriv(s, w0, k1);
        for (int i = 0; i < 6; i++) {
            tmp[i] = s[i] + hh * k1[i];
        }
        deriv(tmp, wHalf, k2);
        for (int i = 0; i < 6; i++) {
            tmp[i] = s[i] + hh * k2[i];
        }
        deriv(tmp, wHalf, k3);
        for (int i = 0; i < 6; i++) {
            tmp[i] = s[i] + h * k3[i];
        }
        deriv(tmp, w1, k4);
        double h6 = h / 6.0;
        for (int i = 0; i < 6; i++) {
            s[i] += h6 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        wMag = w1;
        t += h;
        steps++;
        record();
    }

    /** The cubic Hermite curve from (p0, v0) to (p1, v1), {@code dt} apart, at {@code u} from 0 to 1. */
    private static double hermite(double p0, double v0, double p1, double v1, double dt, double u) {
        double u2 = u * u;
        double u3 = u2 * u;
        double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        double h10 = u3 - 2.0 * u2 + u;
        double h01 = -2.0 * u3 + 3.0 * u2;
        double h11 = u3 - u2;
        return h00 * p0 + h10 * dt * v0 + h01 * p1 + h11 * dt * v1;
    }

    private void record() {
        if (!recordHistory && histCount > 0) {
            return;
        }
        if (histCount >= maxSteps + 2) {
            return;
        }
        int o = histCount * HIST;
        hist[o] = t;
        hist[o + 1] = s[0];
        hist[o + 2] = s[1];
        hist[o + 3] = s[2];
        hist[o + 4] = s[3];
        hist[o + 5] = s[4];
        hist[o + 6] = s[5];
        histCount++;
    }

    private void deriv(double[] y, double w, double[] out) {
        double vx = y[3];
        double vy = y[4];
        double vz = y[5];
        double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double d = -kCd * speed;
        double ax = d * vx;
        double ay = d * vy;
        double az = d * vz - gEff;
        if (w > 0.0 && speed > 0.0) {
            double cl;
            if (clConst == clConst) {
                cl = clConst;
            } else if (clScale != 0.0) {
                double sr = radius * w / speed;
                cl = clScale * (sr < 0.1 ? 1.5 * sr : 0.09 + 0.6 * sr);
            } else {
                cl = 0.0;
            }
            if (cl != 0.0) {
                double m = kL * cl * speed;
                ax += m * (wUy * vz - wUz * vy);
                ay += m * (wUz * vx - wUx * vz);
                az += m * (wUx * vy - wUy * vx);
            }
        }
        out[0] = vx;
        out[1] = vy;
        out[2] = vz;
        out[3] = ax;
        out[4] = ay;
        out[5] = az;
    }

    /**
     * Flies until the ball enters the plane against its outward normal. False when it lands, runs past {@code
     * maxTimeS}, or hits the step cap first.
     */
    public boolean runToPlane(Vec3 planePoint, Vec3 planeNormal, double maxTimeS, Crossing out) {
        return runToPlane(planePoint.x, planePoint.y, planePoint.z, planeNormal.x, planeNormal.y, planeNormal.z, maxTimeS,
                out);
    }

    public boolean runToPlane(double cx, double cy, double cz, double nx, double ny, double nz, double maxTimeS,
                              Crossing out) {
        out.clear();
        double sPrev = (s[0] - cx) * nx + (s[1] - cy) * ny + (s[2] - cz) * nz;
        while (steps < maxSteps) {
            double tPrev = t;
            System.arraycopy(s, 0, prev, 0, 6);
            step();
            double sNew = (s[0] - cx) * nx + (s[1] - cy) * ny + (s[2] - cz) * nz;
            if (sPrev > 0.0 && sNew <= 0.0) {
                hermiteCrossing(prev, tPrev, s, t, cx, cy, cz, nx, ny, nz, out);
                endT = out.tS;
                endCrossed = true;
                return true;
            }
            sPrev = sNew;
            if ((stopBelowFloor && s[2] < 0.0) || t > maxTimeS) {
                break;
            }
        }
        endT = t;
        return false;
    }

    /** The plane crossing between two states {@code dt} apart: a cubic Hermite curve and 3 secant steps. */
    public static void hermiteCrossing(double[] a, double ta, double[] b, double tb, double cx, double cy, double cz,
                                       double nx, double ny, double nz, Crossing out) {
        double dt = tb - ta;
        double s0 = (a[0] - cx) * nx + (a[1] - cy) * ny + (a[2] - cz) * nz;
        double s1 = (b[0] - cx) * nx + (b[1] - cy) * ny + (b[2] - cz) * nz;
        double u0 = 0.0;
        double f0 = s0;
        double u1 = 1.0;
        double f1 = s1;
        for (int it = 0; it < 3; it++) {
            double den = f1 - f0;
            if (den == 0.0) {
                break;
            }
            double u2 = u1 - f1 * (u1 - u0) / den;
            if (u2 < 0.0) {
                u2 = 0.0;
            } else if (u2 > 1.0) {
                u2 = 1.0;
            }
            u0 = u1;
            f0 = f1;
            u1 = u2;
            f1 = (hermite(a[0], a[3], b[0], b[3], dt, u2) - cx) * nx + (hermite(a[1], a[4], b[1], b[4], dt, u2) - cy) * ny
                    + (hermite(a[2], a[5], b[2], b[5], dt, u2) - cz) * nz;
        }
        double u = u1;
        double u2 = u * u;
        double d00 = 6.0 * u2 - 6.0 * u;
        double d10 = 3.0 * u2 - 4.0 * u + 1.0;
        double d01 = -6.0 * u2 + 6.0 * u;
        double d11 = 3.0 * u2 - 2.0 * u;
        out.found = true;
        out.tS = ta + u * dt;
        out.x = hermite(a[0], a[3], b[0], b[3], dt, u);
        out.y = hermite(a[1], a[4], b[1], b[4], dt, u);
        out.z = hermite(a[2], a[5], b[2], b[5], dt, u);
        out.vx = (d00 * a[0] + d01 * b[0]) / dt + d10 * a[3] + d11 * b[3];
        out.vy = (d00 * a[1] + d01 * b[1]) / dt + d10 * a[4] + d11 * b[4];
        out.vz = (d00 * a[2] + d01 * b[2]) / dt + d10 * a[5] + d11 * b[5];
    }

    /** Positions (x, y, z) equally spaced in time from the launch to the end of the last run. */
    public void sampleArc(int points, float[] outXyz) {
        if (points < 1 || histCount == 0) {
            return;
        }
        double tEnd = endCrossed ? endT : t;
        int last = histCount - 1;
        double tLast = hist[last * HIST];
        if (tEnd > tLast) {
            tEnd = tLast;
        }
        for (int i = 0; i < points; i++) {
            double ts = points == 1 ? 0.0 : tEnd * i / (points - 1);
            int j = (int) (ts / h);
            if (j >= last) {
                j = last - 1;
            }
            int o = 3 * i;
            if (j < 0) {
                outXyz[o] = (float) hist[1];
                outXyz[o + 1] = (float) hist[2];
                outXyz[o + 2] = (float) hist[3];
                continue;
            }
            int a = j * HIST;
            int b = a + HIST;
            double dt = hist[b] - hist[a];
            double u = (ts - hist[a]) / dt;
            for (int c = 1; c <= 3; c++) {
                outXyz[o + c - 1] = (float) hermite(hist[a + c], hist[a + 3 + c], hist[b + c], hist[b + 3 + c], dt, u);
            }
        }
    }

    /** Steps the last run took. */
    public int lastStepCount() {
        return steps;
    }

    public double t() {
        return t;
    }

    public double px() {
        return s[0];
    }

    public double py() {
        return s[1];
    }

    public double pz() {
        return s[2];
    }

    public double vx() {
        return s[3];
    }

    public double vy() {
        return s[4];
    }

    public double vz() {
        return s[5];
    }

    public double spinRadPerS() {
        return wMag;
    }

    public void state(double[] out) {
        System.arraycopy(s, 0, out, 0, 6);
    }

    /** 0.5 |v|^2 + g_eff z. */
    public double energyPerKg() {
        return 0.5 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]) + gEff * s[2];
    }

    /** The backspin vector for a launch along {@code (vx, vy, vz)}: horizontal, to the right of the travel. */
    public static void backspin(double vx, double vy, double vz, double spinRadPerS, Vec3 out) {
        double n = Math.sqrt(vx * vx + vy * vy);
        if (n == 0.0) {
            out.zero();
            return;
        }
        out.set(spinRadPerS * vy / n, -spinRadPerS * vx / n, 0.0);
    }
}
