package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * The ball's flight in still air (SHOT-PHYSICS.md 6): fixed-step classic RK4 on the 6-number state (position, velocity),
 * field frame F, z up:
 * <pre>
 * dv/dt = -g_eff z_hat - k Cd |v| v + k CL(S) |v| (w_hat x v),   k = rho A / (2 m),  g_eff = g (1 - rho V_ball / m)
 * S = r_b |w| / |v|,  CL(S) = clScale f(S)  (4.4)
 * </pre>
 * The spin keeps its axis (no torque in the model) and only decays, {@code |w|(t) = |w0| exp(-t / tau)}, so it is
 * carried analytically instead of as 3 more states: the per-step factors {@code exp(-h / 2 tau)} and
 * {@code exp(-h / tau)} are computed once per ball and step (not per run), and the RK4 stages use the spin at their own
 * times. With {@code spinDecayTauS} 0 the spin is constant. This is the same solution as the 9-state form of 6.1 to
 * rounding.
 * <p>
 * Only {@code + - * /} and {@code Math.sqrt} on the step path, {@code StrictMath} elsewhere, so two runs with the same
 * inputs are bit-identical on any JVM (6.2). No allocation after construction. A run stops at the plane crossing, when z
 * drops below 0 (unless turned off), past {@code maxTimeS}, or at the step cap (250 by default, the 1.2 s flight-time
 * limit at 5 ms).
 */
public final class FlightModel {
    /** The robot-side cap: 250 steps (SHOT-PHYSICS.md 6.2). */
    public static final int DEFAULT_MAX_STEPS = 250;
    /** The longest flight a run follows (s). */
    public static final double DEFAULT_MAX_TIME_S = 2.0;

    private static final int HIST = 7; // t, px, py, pz, vx, vy, vz

    private final int maxSteps;
    private final double[] hist;
    private boolean recordHistory = true;
    private boolean stopBelowFloor = true;

    private BallSpec ball;
    private AirSpec air;
    private double h;
    private double kCd;
    private double kL;
    private double gEff;
    private double radius;
    private double clScale;
    private double clConst = Double.NaN;
    private boolean buoyancy = true;
    private double decayHalf = 1.0;
    private double decayFull = 1.0;

    // state
    private final double[] s = new double[6];
    private double t;
    private int steps;
    private int histCount;
    private double wUx;
    private double wUy;
    private double wUz;
    private double wMag;
    private long derivCalls;

    // RK4 scratch
    private final double[] k1 = new double[6];
    private final double[] k2 = new double[6];
    private final double[] k3 = new double[6];
    private final double[] k4 = new double[6];
    private final double[] tmp = new double[6];
    private final double[] prev = new double[6];

    // the last run's end
    private double endT;
    private boolean endCrossed;

    /** A model with the robot's 250-step cap. */
    public FlightModel(BallSpec ball, AirSpec air, double stepS) {
        this(ball, air, stepS, DEFAULT_MAX_STEPS);
    }

    /** A model with its own step cap (the surface builder and long tests use more; preallocates the step history). */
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

    /** Changes the ball (recomputes the coefficients; no allocation). */
    public void setBall(BallSpec b) {
        ball = b;
        recompute();
    }

    /** Changes the air. */
    public void setAir(AirSpec a) {
        air = a;
        recompute();
    }

    /** Changes the step (s). */
    public void setStep(double stepS) {
        if (!(stepS > 0.0)) {
            throw new IllegalArgumentException("FlightModel: step must be positive");
        }
        h = stepS;
        recompute();
    }

    /** Test hook (MagnusTest, the 4.3 table): a constant CL in place of CL(S); NaN = the curve (the default). */
    public void setConstantCl(double cl) {
        clConst = cl;
    }

    /** Test hook (the 4.3 table): false leaves buoyancy out. Default true (kept in the model, 6.2). */
    public void setBuoyancy(boolean on) {
        buoyancy = on;
        recompute();
    }

    /** false: a run does not stop when z drops below 0 (the surface builder's negative heights). Default true. */
    public void setStopBelowFloor(boolean on) {
        stopBelowFloor = on;
    }

    /** false: no step history is kept ({@link #sampleArc} then has only the start). Default true. */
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

    public double stepS() {
        return h;
    }

    public int maxSteps() {
        return maxSteps;
    }

    /** Gravity less buoyancy, as the model uses it. */
    public double gEff() {
        return gEff;
    }

    /** Starts a flight at {@code p0} with velocity {@code v0} and spin vector {@code spin0} (rad/s, F). */
    public void setLaunch(Vec3 p0, Vec3 v0, Vec3 spin0) {
        setLaunch(p0.x, p0.y, p0.z, v0.x, v0.y, v0.z, spin0.x, spin0.y, spin0.z);
    }

    /** {@link #setLaunch(Vec3, Vec3, Vec3)} from numbers. */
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

    /** One RK4 step of {@link #stepS}. */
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
        derivCalls++;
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
     * Flies until the ball enters the plane through {@code planePoint} with outward normal {@code planeNormal} (unit):
     * the signed distance {@code (p - C) . n} goes from positive to zero or negative. The crossing comes from the cubic
     * Hermite curve between the two bracketing states, solved with 3 secant steps. Stops without a crossing below z 0
     * (when on), past {@code maxTimeS}, or at the step cap. Returns {@code out.found}.
     */
    public boolean runToPlane(Vec3 planePoint, Vec3 planeNormal, double maxTimeS, Crossing out) {
        return runToPlane(planePoint.x, planePoint.y, planePoint.z, planeNormal.x, planeNormal.y, planeNormal.z, maxTimeS,
                out);
    }

    /** {@link #runToPlane(Vec3, Vec3, double, Crossing)} from numbers. */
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

    /**
     * The plane crossing between two states by a cubic Hermite curve and 3 secant steps on its signed distance (static
     * so the surface builder uses the same code). Allocation-free.
     */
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
            f1 = hermiteDistance(a, b, dt, u2, cx, cy, cz, nx, ny, nz);
        }
        double u = u1;
        double u2 = u * u;
        double u3 = u2 * u;
        double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        double h10 = u3 - 2.0 * u2 + u;
        double h01 = -2.0 * u3 + 3.0 * u2;
        double h11 = u3 - u2;
        double d00 = 6.0 * u2 - 6.0 * u;
        double d10 = 3.0 * u2 - 4.0 * u + 1.0;
        double d01 = -6.0 * u2 + 6.0 * u;
        double d11 = 3.0 * u2 - 2.0 * u;
        out.found = true;
        out.tS = ta + u * dt;
        out.x = h00 * a[0] + h10 * dt * a[3] + h01 * b[0] + h11 * dt * b[3];
        out.y = h00 * a[1] + h10 * dt * a[4] + h01 * b[1] + h11 * dt * b[4];
        out.z = h00 * a[2] + h10 * dt * a[5] + h01 * b[2] + h11 * dt * b[5];
        out.vx = (d00 * a[0] + d01 * b[0]) / dt + d10 * a[3] + d11 * b[3];
        out.vy = (d00 * a[1] + d01 * b[1]) / dt + d10 * a[4] + d11 * b[4];
        out.vz = (d00 * a[2] + d01 * b[2]) / dt + d10 * a[5] + d11 * b[5];
    }

    private static double hermiteDistance(double[] a, double[] b, double dt, double u, double cx, double cy, double cz,
                                          double nx, double ny, double nz) {
        double u2 = u * u;
        double u3 = u2 * u;
        double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        double h10 = u3 - 2.0 * u2 + u;
        double h01 = -2.0 * u3 + 3.0 * u2;
        double h11 = u3 - u2;
        double x = h00 * a[0] + h10 * dt * a[3] + h01 * b[0] + h11 * dt * b[3];
        double y = h00 * a[1] + h10 * dt * a[4] + h01 * b[1] + h11 * dt * b[4];
        double z = h00 * a[2] + h10 * dt * a[5] + h01 * b[2] + h11 * dt * b[5];
        return (x - cx) * nx + (y - cy) * ny + (z - cz) * nz;
    }

    /**
     * {@code points} positions equally spaced in time from the launch to the end of the last run (the crossing, or the
     * last step), as x, y, z floats; each from the cubic Hermite curve between the stored steps (ShotArc). Needs the
     * history on and {@code outXyz.length >= 3 points}. Allocation-free.
     */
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
            double u2 = u * u;
            double u3 = u2 * u;
            double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
            double h10 = u3 - 2.0 * u2 + u;
            double h01 = -2.0 * u3 + 3.0 * u2;
            double h11 = u3 - u2;
            for (int c = 0; c < 3; c++) {
                outXyz[o + c] = (float) (h00 * hist[a + 1 + c] + h10 * dt * hist[a + 4 + c] + h01 * hist[b + 1 + c]
                        + h11 * dt * hist[b + 4 + c]);
            }
        }
    }

    /** Steps the last run took (ShotOpCountTest). */
    public int lastStepCount() {
        return steps;
    }

    /** Derivative evaluations since construction (ShotOpCountTest). */
    public long derivativeCalls() {
        return derivCalls;
    }

    /** The current state. */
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

    /** The current spin magnitude (rad/s). */
    public double spinRadPerS() {
        return wMag;
    }

    /** Copies the current state (px, py, pz, vx, vy, vz) into {@code out}. */
    public void state(double[] out) {
        System.arraycopy(s, 0, out, 0, 6);
    }

    /** Mechanical energy per kilogram, 0.5 |v|^2 + g_eff z (FlightModelEnergyTest). */
    public double energyPerKg() {
        return 0.5 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]) + gEff * s[2];
    }

    /**
     * Backspin for a launch along {@code (vx, vy, vz)}: the unit axis to the right of the travel, normalize(v x z_hat),
     * times {@code spinRadPerS}, into {@code out} (6.1). A vertical launch gets no backspin axis (zero).
     */
    public static void backspin(double vx, double vy, double vz, double spinRadPerS, Vec3 out) {
        // v x z_hat = (vy, -vx, 0)
        double n = Math.sqrt(vx * vx + vy * vy);
        if (n == 0.0) {
            out.zero();
            return;
        }
        out.set(spinRadPerS * vy / n, -spinRadPerS * vx / n, 0.0);
    }
}
