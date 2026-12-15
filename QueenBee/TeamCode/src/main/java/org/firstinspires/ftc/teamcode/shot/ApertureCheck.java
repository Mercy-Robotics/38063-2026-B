package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * What counts as a make (SHOT-PHYSICS.md 7.2 for a CELL, 7.5 for the FLOWER top ring), at the crossing of the target
 * plane, with the ball center p* and the path direction d = v / |v| there:
 * <ol>
 *   <li><b>Entering:</b> {@code d . n < 0}.</li>
 *   <li><b>Projected aperture:</b> the opening and p* projected onto the plane square to d; the edge clearance
 *       {@code c} is the signed distance from p* to the projected boundary (inside positive) minus r_b. A sphere moving
 *       on a straight line clears a flat edge exactly when {@code c >= 0}.</li>
 *   <li><b>Entry angle:</b> {@code beta = asin(-d . n)} at least {@code target.betaMinRad}.</li>
 *   <li><b>Descent window:</b> the descent below horizontal inside {@code [descentMinRad, descentMaxRad]} (a rising ball
 *       never counts).</li>
 *   <li><b>Arrival speed:</b> at most {@code target.arriveMaxMps}.</li>
 *   <li><b>Clear path:</b> the sampled arc misses every obstacle capsule inflated by r_b.</li>
 * </ol>
 * The margins are measured in the projected plane along the projected width axis ({@code mLat}) and the projected
 * height axis ({@code mVert}), from p* to the boundary in each direction, minus r_b (the 7.2 table). The FLOWER top is a
 * cylinder (7.5): the top-face circle projects to an ellipse (semi-axes R across the path and R sin(descent) along it;
 * the thin-edge bound), and over the ring depth h the center must stay within R - r_b of the axis horizontally; both
 * limits are applied and the smaller wins. {@link #bestAimPoint} (INIT only) scans the CELL's center column for the
 * point with the highest P(make) for a budget.
 * <p>
 * Pure Java, SI, field frame; allocation-free after construction ({@code StrictMath} for every transcendental call).
 */
public final class ApertureCheck {
    /** Points of the polygon used for the ellipse distance on the FLOWER top (error R (1 - cos(pi / 64)), 0.06 mm). */
    static final int ELLIPSE_POINTS = 64;
    /** The largest projected polygon {@link Result} keeps. */
    public static final int MAX_PROJECTED = ELLIPSE_POINTS;
    /** The unit circle at {@link #ELLIPSE_POINTS} points (computed once, so a check makes no trig call for it). */
    private static final double[] CIRCLE_COS = new double[ELLIPSE_POINTS];
    private static final double[] CIRCLE_SIN = new double[ELLIPSE_POINTS];

    static {
        for (int i = 0; i < ELLIPSE_POINTS; i++) {
            double th = 2.0 * Math.PI * i / ELLIPSE_POINTS;
            CIRCLE_COS[i] = StrictMath.cos(th);
            CIRCLE_SIN[i] = StrictMath.sin(th);
        }
    }

    /** Transcendental calls made by {@link #evaluate} since construction (ShotOpCountTest). */
    public long transcendentalCalls;

    /** One check's answer. */
    public static final class Result {
        public boolean entering;
        public boolean inside;
        public boolean betaOk;
        public boolean descentOk;
        public boolean arriveOk;
        public boolean pathClear;
        /** All six true and the clearance at least 0. */
        public boolean make;
        /** Edge clearance c (m): signed distance to the projected boundary minus r_b. */
        public double clearanceM;
        public double mLatPlus;
        public double mLatMinus;
        public double mVertPlus;
        public double mVertMinus;
        public double betaRad;
        public double descentRad;
        public double arriveMps;
        /** The crossing's offset from the aim point in the projected plane (lateral, vertical) and its length. */
        public double biasLatM;
        public double biasVertM;
        public double missM;
        /**
         * The projected opening (not shrunk), counter-clockwise, relative to p* in (lateral, vertical) meters: the region
         * {@code ShotUncertainty} integrates after shrinking it by r_b. For the FLOWER it holds the window rectangle
         * already shrunk ({@link #shrunk} true).
         */
        public final double[] polyU = new double[MAX_PROJECTED];
        public final double[] polyV = new double[MAX_PROJECTED];
        public int polyCount;
        public boolean shrunk;

        public void clear() {
            entering = false;
            inside = false;
            betaOk = false;
            descentOk = false;
            arriveOk = false;
            pathClear = false;
            make = false;
            clearanceM = -1.0;
            mLatPlus = -1.0;
            mLatMinus = -1.0;
            mVertPlus = -1.0;
            mVertMinus = -1.0;
            betaRad = 0.0;
            descentRad = 0.0;
            arriveMps = 0.0;
            biasLatM = 0.0;
            biasVertM = 0.0;
            missM = 0.0;
            polyCount = 0;
            shrunk = false;
        }
    }

    // scratch
    private final Vec3 d = new Vec3();
    private final Vec3 e1 = new Vec3();
    private final Vec3 e2 = new Vec3();
    private final Vec3 q = new Vec3();
    private final double[] el = new double[2];
    private final double[] ru = new double[ELLIPSE_POINTS];
    private final double[] rv = new double[ELLIPSE_POINTS];
    private final double[] iv = new double[2];
    private final ShotUncertainty integrator;
    private final Result scan = new Result();
    private final Crossing scanCrossing = new Crossing();

    /** A check; {@code integrator} serves {@link #bestAimPoint} only (may be null when that is not used). */
    public ApertureCheck(ShotUncertainty integrator) {
        this.integrator = integrator;
    }

    public ApertureCheck() {
        this(null);
    }

    /**
     * Checks a crossing against the target (conditions 1 to 5 and the margins) and, when {@code arcXyz} is given, the
     * clear path over its first {@code arcPoints} points (condition 6). Without an arc the path counts as clear only when
     * the target has no obstacles.
     */
    public void evaluate(ShotTarget t, Crossing c, double ballRadiusM, float[] arcXyz, int arcPoints, Result out) {
        out.clear();
        if (!t.valid || !c.found || !finite(c)) {
            return;
        }
        double speed = Math.sqrt(c.vx * c.vx + c.vy * c.vy + c.vz * c.vz);
        if (!(speed > 1e-9)) {
            return;
        }
        d.set(c.vx / speed, c.vy / speed, c.vz / speed);
        double dn = d.dot(t.normal);
        out.entering = dn < 0.0;
        out.betaRad = StrictMath.asin(clamp(-dn, -1.0, 1.0));
        transcendentalCalls += 2;
        out.betaOk = out.entering && out.betaRad >= t.betaMinRad;
        out.descentRad = StrictMath.asin(clamp(-d.z, -1.0, 1.0));
        out.descentOk = out.descentRad >= t.descentMinRad && out.descentRad <= t.descentMaxRad;
        out.arriveMps = speed;
        out.arriveOk = speed <= t.arriveMaxMps;

        if (t.kind == ShotTarget.KIND_FLOWER_TOP) {
            cylinder(t, c, ballRadiusM, out);
        } else {
            polygon(t, c, ballRadiusM, out);
        }
        out.inside = out.clearanceM >= 0.0;
        if (arcXyz != null) {
            out.pathClear = pathClear(t, arcXyz, arcPoints, ballRadiusM);
        } else {
            out.pathClear = t.obstacleCount == 0;
        }
        out.make = out.entering && out.inside && out.betaOk && out.descentOk && out.arriveOk && out.pathClear;
    }

    /** {@link #evaluate} without the path (condition 6 then needs a target with no obstacles). */
    public void evaluate(ShotTarget t, Crossing c, double ballRadiusM, Result out) {
        evaluate(t, c, ballRadiusM, null, 0, out);
    }

    /**
     * The projected opening and the margins only (no condition flags, no trig call) for a ball center {@code (px, py, pz)}
     * moving along {@code (ux, uy, uz)} (any length): the solver's per-candidate score (9.4).
     */
    public void margins(ShotTarget t, double px, double py, double pz, double ux, double uy, double uz,
                        double ballRadiusM, Result out) {
        out.clear();
        double n = Math.sqrt(ux * ux + uy * uy + uz * uz);
        if (!t.valid || !(n > 1e-12)) {
            return;
        }
        d.set(ux / n, uy / n, uz / n);
        scanCrossing.found = true;
        scanCrossing.x = px;
        scanCrossing.y = py;
        scanCrossing.z = pz;
        scanCrossing.vx = ux;
        scanCrossing.vy = uy;
        scanCrossing.vz = uz;
        if (t.kind == ShotTarget.KIND_FLOWER_TOP) {
            cylinder(t, scanCrossing, ballRadiusM, out);
        } else {
            polygon(t, scanCrossing, ballRadiusM, out);
        }
        out.inside = out.clearanceM >= 0.0;
    }

    // ------------------------------------------------------------------------------------------------- CELL polygon

    private void polygon(ShotTarget t, Crossing c, double rb, Result out) {
        // e1: the width axis made square to d; e2 = e1 x d points up the projected plane
        double wd = Vec3.dot(t.widthAxis, d);
        e1.set(t.widthAxis.x - wd * d.x, t.widthAxis.y - wd * d.y, t.widthAxis.z - wd * d.z);
        if (!(e1.normalize() > 1e-9)) {
            return;
        }
        e2.cross(e1, d);
        if (Vec3.dot(e2, t.heightAxis) < 0.0) {
            e2.scale(e2, -1.0); // keep "vertical" pointing up the opening whichever way the ball travels
        }
        int n = t.polyCount;
        for (int i = 0; i < n; i++) {
            q.set(t.origin.x + t.polyW[i] * t.widthAxis.x + t.polyH[i] * t.heightAxis.x - c.x,
                    t.origin.y + t.polyW[i] * t.widthAxis.y + t.polyH[i] * t.heightAxis.y - c.y,
                    t.origin.z + t.polyW[i] * t.widthAxis.z + t.polyH[i] * t.heightAxis.z - c.z);
            out.polyU[i] = q.dot(e1);
            out.polyV[i] = q.dot(e2);
        }
        out.polyCount = n;
        if (signedArea(out.polyU, out.polyV, n) < 0.0) {
            reverse(out.polyU, out.polyV, n);
        }
        out.clearanceM = signedDistance(out.polyU, out.polyV, n) - rb;
        rayMargins(out.polyU, out.polyV, n, rb, out);
        bias(t.aim, c, out);
    }

    // ------------------------------------------------------------------------------------------------- FLOWER ring

    private void cylinder(ShotTarget t, Crossing c, double rb, Result out) {
        double r = t.ringRadiusM;
        double sinDesc = -d.z;
        double horiz = Math.sqrt(d.x * d.x + d.y * d.y);
        // e1 horizontal, square to the path, to its right; e2 = e1 x d points up the projected plane
        double ux = 1.0;
        double uy = 0.0;
        if (horiz > 1e-9) {
            ux = d.x / horiz;
            uy = d.y / horiz;
        }
        e1.set(uy, -ux, 0.0);
        e2.cross(e1, d);
        // the top-face circle (about the ring axis, t.origin) projected: an axis-aligned ellipse, semi-axes R and R sin
        q.set(t.origin.x - c.x, t.origin.y - c.y, t.ringTopZM - c.z);
        double cu = q.dot(e1);
        double cv = q.dot(e2);
        double a = r;
        double b = r * Math.abs(sinDesc);
        for (int i = 0; i < ELLIPSE_POINTS; i++) {
            ru[i] = cu + a * CIRCLE_COS[i];
            rv[i] = cv + b * CIRCLE_SIN[i];
        }
        double clearance = signedDistance(ru, rv, ELLIPSE_POINTS) - rb;
        double latP = clearance;
        double latM = clearance;
        double vertP = clearance;
        double vertM = clearance;
        if (ellipseRay(cu, cv, a, b, true, iv)) {
            latM = -iv[0] - rb;
            latP = iv[1] - rb;
        }
        if (ellipseRay(cu, cv, a, b, false, iv)) {
            vertM = -iv[0] - rb;
            vertP = iv[1] - rb;
        }
        // the cylinder over the depth h: the center within R - r_b of the axis from the top face down to depth h
        double h = t.ringDepthM;
        if (h > 0.0 && horiz > 1e-9 && sinDesc > 1e-9) {
            double run = h * horiz / sinDesc; // horizontal travel while the ball drops h
            double ox = c.x - t.origin.x;
            double oy = c.y - t.origin.y;
            double par = ox * ux + oy * uy; // along the travel
            double lat = ox * e1.x + oy * e1.y; // across it (along e1)
            double room = r - rb;
            double dTop = Math.sqrt(par * par + lat * lat);
            double dBot = Math.sqrt((par + run) * (par + run) + lat * lat);
            double cyl = room - Math.max(dTop, dBot);
            clearance = Math.min(clearance, cyl);
            double k1 = room * room - par * par;
            double k2 = room * room - (par + run) * (par + run);
            if (k1 >= 0.0 && k2 >= 0.0) {
                double half = Math.min(Math.sqrt(k1), Math.sqrt(k2));
                latP = Math.min(latP, half - lat);
                latM = Math.min(latM, half + lat);
            } else {
                latP = Math.min(latP, cyl);
                latM = Math.min(latM, cyl);
            }
            double k3 = room * room - lat * lat;
            if (k3 >= 0.0) {
                double s = Math.sqrt(k3);
                // par must lie in [-s, s - run]; +par (a long ball) is +e2, scaled by sin(descent)
                vertP = Math.min(vertP, (s - run - par) * sinDesc);
                vertM = Math.min(vertM, (par + s) * sinDesc);
            } else {
                vertP = Math.min(vertP, cyl);
                vertM = Math.min(vertM, cyl);
            }
        }
        out.clearanceM = clearance;
        out.mLatPlus = latP;
        out.mLatMinus = latM;
        out.mVertPlus = vertP;
        out.mVertMinus = vertM;
        // the window for P(make): the rectangle of the margins (already shrunk by r_b)
        out.polyU[0] = -latM;
        out.polyV[0] = -vertM;
        out.polyU[1] = latP;
        out.polyV[1] = -vertM;
        out.polyU[2] = latP;
        out.polyV[2] = vertP;
        out.polyU[3] = -latM;
        out.polyV[3] = vertP;
        out.polyCount = 4;
        out.shrunk = true;
        bias(t.aim, c, out);
    }

    /** Ray margins (both directions along e1 and e2) of a convex polygon about the origin, minus r_b. */
    private void rayMargins(double[] u, double[] v, int n, double rb, Result out) {
        double clearance = out.clearanceM;
        if (chord(u, v, n, true, iv)) {
            out.mLatMinus = -iv[0] - rb;
            out.mLatPlus = iv[1] - rb;
        } else {
            out.mLatMinus = clearance;
            out.mLatPlus = clearance;
        }
        if (chord(u, v, n, false, iv)) {
            out.mVertMinus = -iv[0] - rb;
            out.mVertPlus = iv[1] - rb;
        } else {
            out.mVertMinus = clearance;
            out.mVertPlus = clearance;
        }
    }

    /**
     * The interval of the line v = 0 ({@code alongU}) or u = 0 inside the convex polygon, into {@code o} (min, max);
     * false when the line misses it.
     */
    static boolean chord(double[] u, double[] v, int n, boolean alongU, double[] o) {
        double lo = Double.POSITIVE_INFINITY;
        double hi = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            double a0 = alongU ? v[i] : u[i];
            double a1 = alongU ? v[j] : u[j];
            double b0 = alongU ? u[i] : v[i];
            double b1 = alongU ? u[j] : v[j];
            if ((a0 <= 0.0 && a1 >= 0.0) || (a0 >= 0.0 && a1 <= 0.0)) {
                double x;
                if (a1 == a0) {
                    lo = Math.min(lo, Math.min(b0, b1));
                    hi = Math.max(hi, Math.max(b0, b1));
                    continue;
                }
                x = b0 + (b1 - b0) * (0.0 - a0) / (a1 - a0);
                lo = Math.min(lo, x);
                hi = Math.max(hi, x);
            }
        }
        if (lo > hi) {
            return false;
        }
        o[0] = lo;
        o[1] = hi;
        return true;
    }

    /** The interval of the axis line (u when {@code alongU}) inside an axis-aligned ellipse; false when missed. */
    private static boolean ellipseRay(double cu, double cv, double a, double b, boolean alongU, double[] o) {
        if (alongU) {
            if (!(b > 0.0)) {
                return false;
            }
            double k = 1.0 - (cv * cv) / (b * b);
            if (!(k >= 0.0)) {
                return false;
            }
            double half = a * Math.sqrt(k);
            o[0] = cu - half;
            o[1] = cu + half;
        } else {
            double k = 1.0 - (cu * cu) / (a * a);
            if (!(k >= 0.0)) {
                return false;
            }
            double half = b * Math.sqrt(k);
            o[0] = cv - half;
            o[1] = cv + half;
        }
        return true;
    }

    private void bias(Vec3 aim, Crossing c, Result out) {
        q.set(c.x - aim.x, c.y - aim.y, c.z - aim.z);
        out.biasLatM = q.dot(e1);
        out.biasVertM = q.dot(e2);
        out.missM = Math.sqrt(out.biasLatM * out.biasLatM + out.biasVertM * out.biasVertM);
    }

    // ------------------------------------------------------------------------------------------------- polygon math

    /** The signed area of a polygon (positive counter-clockwise). */
    static double signedArea(double[] u, double[] v, int n) {
        double s = 0.0;
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            s += u[i] * v[j] - u[j] * v[i];
        }
        return 0.5 * s;
    }

    static void reverse(double[] u, double[] v, int n) {
        for (int i = 0, j = n - 1; i < j; i++, j--) {
            double tu = u[i];
            u[i] = u[j];
            u[j] = tu;
            double tv = v[i];
            v[i] = v[j];
            v[j] = tv;
        }
    }

    /**
     * Signed distance from the origin to the boundary of a convex counter-clockwise polygon (inside positive): the
     * smallest edge-line distance inside, minus the distance to the nearest edge segment outside.
     */
    static double signedDistance(double[] u, double[] v, int n) {
        double minLine = Double.POSITIVE_INFINITY;
        boolean inside = true;
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            double ex = u[j] - u[i];
            double ey = v[j] - v[i];
            double len = Math.sqrt(ex * ex + ey * ey);
            if (!(len > 0.0)) {
                continue;
            }
            // inward (left) normal of a counter-clockwise edge
            double dist = (-ey * (0.0 - u[i]) + ex * (0.0 - v[i])) / len;
            if (dist < 0.0) {
                inside = false;
            }
            minLine = Math.min(minLine, dist);
        }
        if (inside) {
            return minLine;
        }
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            best = Math.min(best, segmentDistance(u[i], v[i], u[j], v[j]));
        }
        return -best;
    }

    /** Distance from the origin to the segment a-b. */
    static double segmentDistance(double ax, double ay, double bx, double by) {
        double ex = bx - ax;
        double ey = by - ay;
        double len2 = ex * ex + ey * ey;
        double s = len2 > 0.0 ? clamp(-(ax * ex + ay * ey) / len2, 0.0, 1.0) : 0.0;
        double px = ax + s * ex;
        double py = ay + s * ey;
        return Math.sqrt(px * px + py * py);
    }

    // ------------------------------------------------------------------------------------------------- clear path

    /**
     * Condition 6: every segment of the sampled arc misses every obstacle capsule by more than the capsule radius plus
     * r_b (segment-to-segment distance, so a fast ball cannot skip a leg between two samples).
     */
    public static boolean pathClear(ShotTarget t, float[] xyz, int points, double ballRadiusM) {
        for (int k = 0; k < t.obstacleCount; k++) {
            double r = t.obsRadius[k] + ballRadiusM;
            for (int i = 0; i + 1 < points; i++) {
                int a = 3 * i;
                double d2 = segSegDist2(xyz[a], xyz[a + 1], xyz[a + 2], xyz[a + 3], xyz[a + 4], xyz[a + 5],
                        t.obsAx[k], t.obsAy[k], t.obsAz[k], t.obsBx[k], t.obsBy[k], t.obsBz[k]);
                if (d2 < r * r) {
                    return false;
                }
            }
            if (points == 1) {
                double d2 = segSegDist2(xyz[0], xyz[1], xyz[2], xyz[0], xyz[1], xyz[2],
                        t.obsAx[k], t.obsAy[k], t.obsAz[k], t.obsBx[k], t.obsBy[k], t.obsBz[k]);
                if (d2 < r * r) {
                    return false;
                }
            }
        }
        return true;
    }

    /** Squared distance between segments p0-p1 and q0-q1 (the closest-points method, clamped). */
    static double segSegDist2(double p0x, double p0y, double p0z, double p1x, double p1y, double p1z,
                              double q0x, double q0y, double q0z, double q1x, double q1y, double q1z) {
        double ux = p1x - p0x;
        double uy = p1y - p0y;
        double uz = p1z - p0z;
        double vx = q1x - q0x;
        double vy = q1y - q0y;
        double vz = q1z - q0z;
        double wx = p0x - q0x;
        double wy = p0y - q0y;
        double wz = p0z - q0z;
        double a = ux * ux + uy * uy + uz * uz;
        double b = ux * vx + uy * vy + uz * vz;
        double c = vx * vx + vy * vy + vz * vz;
        double dd = ux * wx + uy * wy + uz * wz;
        double e = vx * wx + vy * wy + vz * wz;
        double den = a * c - b * b;
        double s;
        double t;
        if (a <= 1e-18 && c <= 1e-18) {
            s = 0.0;
            t = 0.0;
        } else if (a <= 1e-18) {
            s = 0.0;
            t = clamp(e / c, 0.0, 1.0);
        } else if (c <= 1e-18) {
            t = 0.0;
            s = clamp(-dd / a, 0.0, 1.0);
        } else {
            s = den > 1e-18 ? clamp((b * e - c * dd) / den, 0.0, 1.0) : 0.0;
            t = (b * s + e) / c;
            if (t < 0.0) {
                t = 0.0;
                s = clamp(-dd / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = clamp((b - dd) / a, 0.0, 1.0);
            }
        }
        double dx = wx + s * ux - t * vx;
        double dy = wy + s * uy - t * vy;
        double dz = wz + s * uz - t * vz;
        return dx * dx + dy * dy + dz * dz;
    }

    // ------------------------------------------------------------------------------------------------- INIT

    /**
     * INIT only (7.1): the point on the CELL's center column (width 0) with the highest P(make) for a head-on path at
     * {@code descentRad} and the given spreads, scanned in 5 mm steps up the opening; written to {@code out} (field
     * frame). Falls back to the target's aim point when there is no polygon or no integrator.
     */
    public void bestAimPoint(ShotTarget t, double ballRadiusM, double sigLatM, double sigVertM, double descentRad,
                             Vec3 out) {
        out.set(t.aim);
        if (integrator == null || t.kind != ShotTarget.KIND_HIVE_CELL || t.polyCount < 3) {
            return;
        }
        double top = 0.0;
        for (int i = 0; i < t.polyCount; i++) {
            top = Math.max(top, t.polyH[i]);
        }
        // a head-on path: horizontal part along the inward normal's horizontal direction, down at descentRad
        double nx = -t.normal.x;
        double ny = -t.normal.y;
        double nh = Math.sqrt(nx * nx + ny * ny);
        if (!(nh > 1e-9)) {
            return;
        }
        double cd = StrictMath.cos(descentRad);
        double sd = StrictMath.sin(descentRad);
        double bestP = -1.0;
        for (double h = 0.005; h < top; h += 0.005) {
            double px = t.origin.x + h * t.heightAxis.x;
            double py = t.origin.y + h * t.heightAxis.y;
            double pz = t.origin.z + h * t.heightAxis.z;
            scanCrossing.clear();
            scanCrossing.found = true;
            scanCrossing.x = px;
            scanCrossing.y = py;
            scanCrossing.z = pz;
            scanCrossing.vx = cd * nx / nh;
            scanCrossing.vy = cd * ny / nh;
            scanCrossing.vz = -sd;
            polygonOnly(t, scanCrossing, ballRadiusM, scan);
            double pm = integrator.pMake(scan, ballRadiusM, sigLatM, sigVertM);
            if (pm > bestP) {
                bestP = pm;
                out.set(px, py, pz);
            }
        }
    }

    /** The projected polygon and margins only (no condition flags), for {@link #bestAimPoint}. */
    private void polygonOnly(ShotTarget t, Crossing c, double rb, Result out) {
        out.clear();
        double speed = Math.sqrt(c.vx * c.vx + c.vy * c.vy + c.vz * c.vz);
        d.set(c.vx / speed, c.vy / speed, c.vz / speed);
        polygon(t, c, rb, out);
    }

    private static boolean finite(Crossing c) {
        return Double.isFinite(c.x) && Double.isFinite(c.y) && Double.isFinite(c.z) && Double.isFinite(c.vx)
                && Double.isFinite(c.vy) && Double.isFinite(c.vz);
    }

    static double clamp(double x, double lo, double hi) {
        return x < lo ? lo : (x > hi ? hi : x);
    }
}
