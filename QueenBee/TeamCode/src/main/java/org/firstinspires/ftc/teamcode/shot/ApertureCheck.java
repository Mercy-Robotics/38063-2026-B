package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * Decides whether a crossing of the target plane is a make: entering, inside the opening projected across the path
 * (less the ball radius), entry angle, descent window, arrival speed, and a clear path. The FLOWER top is a cylinder:
 * the projected top circle and the bore over the ring depth both apply, and the smaller margin wins.
 */
public final class ApertureCheck {
    /** Points of the FLOWER ellipse's polygon (distance error about 0.1% of the radius). */
    static final int ELLIPSE_POINTS = 64;
    public static final int MAX_PROJECTED = ELLIPSE_POINTS;
    private static final double[] CIRCLE_COS = new double[ELLIPSE_POINTS];
    private static final double[] CIRCLE_SIN = new double[ELLIPSE_POINTS];

    static {
        for (int i = 0; i < ELLIPSE_POINTS; i++) {
            double th = 2.0 * Math.PI * i / ELLIPSE_POINTS;
            CIRCLE_COS[i] = StrictMath.cos(th);
            CIRCLE_SIN[i] = StrictMath.sin(th);
        }
    }

    public static final class Result {
        public boolean entering;
        public boolean inside;
        public boolean betaOk;
        public boolean descentOk;
        public boolean arriveOk;
        public boolean pathClear;
        /** All six conditions. */
        public boolean make;
        /** Distance from the crossing to the projected edge, less the ball radius; negative outside. */
        public double clearanceM;
        public double mLatPlus;
        public double mLatMinus;
        public double mVertPlus;
        public double mVertMinus;
        public double betaRad;
        public double descentRad;
        public double arriveMps;
        /** The crossing's offset from the aim point in the projected plane. */
        public double biasLatM;
        public double biasVertM;
        public double missM;
        /** The projected opening, counter-clockwise, relative to the crossing (lateral, vertical; m). */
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

    private final Vec3 d = new Vec3();
    private final Vec3 e1 = new Vec3();
    private final Vec3 e2 = new Vec3();
    private final Vec3 q = new Vec3();
    private final double[] el = new double[2];
    private final double[] ru = new double[ELLIPSE_POINTS];
    private final double[] rv = new double[ELLIPSE_POINTS];
    private final double[] iv = new double[2];
    private final Crossing scanCrossing = new Crossing();

    /**
     * Checks a crossing. {@code arcXyz} holds {@code arcPoints} (x, y, z) triples; null fails a target with obstacles.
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
        out.pathClear = arcXyz != null ? pathClear(t, arcXyz, arcPoints, ballRadiusM) : t.obstacleCount == 0;
        out.make = out.entering && out.inside && out.betaOk && out.descentOk && out.arriveOk && out.pathClear;
    }

    /** The projected opening and the margins only, for a ball center {@code p} moving along {@code u}. */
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

    private void polygon(ShotTarget t, Crossing c, double rb, Result out) {
        // e1: the width axis made square to the path; e2 points up the projected plane
        double wd = Vec3.dot(t.widthAxis, d);
        e1.set(t.widthAxis.x - wd * d.x, t.widthAxis.y - wd * d.y, t.widthAxis.z - wd * d.z);
        if (!(e1.normalize() > 1e-9)) {
            return;
        }
        e2.cross(e1, d);
        if (Vec3.dot(e2, t.heightAxis) < 0.0) {
            e2.scale(e2, -1.0); // keep e2 up the opening whichever way the ball travels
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

    private void cylinder(ShotTarget t, Crossing c, double rb, Result out) {
        double a = t.ringRadiusM;
        double sinDesc = -d.z;
        double horiz = Math.sqrt(d.x * d.x + d.y * d.y);
        // e1: horizontal, to the path's right; e2 points up the projected plane
        double ux = 1.0;
        double uy = 0.0;
        if (horiz > 1e-9) {
            ux = d.x / horiz;
            uy = d.y / horiz;
        }
        e1.set(uy, -ux, 0.0);
        e2.cross(e1, d);
        // the top circle projects to an axis-aligned ellipse
        q.set(t.origin.x - c.x, t.origin.y - c.y, t.ringTopZM - c.z);
        double cu = q.dot(e1);
        double cv = q.dot(e2);
        double b = a * Math.abs(sinDesc);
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
        // the bore: the center stays within (ring radius - ball radius) of the axis from the top face down to the ring
        // depth
        double h = t.ringDepthM;
        if (h > 0.0 && horiz > 1e-9 && sinDesc > 1e-9) {
            double run = h * horiz / sinDesc; // horizontal travel over the ring depth
            double ox = c.x - t.origin.x;
            double oy = c.y - t.origin.y;
            double par = ox * ux + oy * uy; // along the travel
            double lat = ox * e1.x + oy * e1.y; // across it
            double room = a - rb;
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
                // par must lie in [-s, s - run]; +par (long) is +e2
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
        // for P(make): the rectangle of the margins, already shrunk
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

    /** The distance from the crossing to the edge along each axis, less the ball radius. */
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

    /** The interval of an axis inside a convex polygon, into {@code o}. False when it misses. */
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
                if (a1 == a0) {
                    lo = Math.min(lo, Math.min(b0, b1));
                    hi = Math.max(hi, Math.max(b0, b1));
                    continue;
                }
                double x = b0 + (b1 - b0) * (0.0 - a0) / (a1 - a0);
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

    /** The interval of an axis inside an axis-aligned ellipse, into {@code o}. False when it misses. */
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

    /** Positive counter-clockwise. */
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

    /** Distance from the origin to a convex counter-clockwise polygon's edge; negative outside. */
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
            // the inward normal of a counter-clockwise edge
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

    /** True when the sampled arc misses every obstacle capsule by more than the ball radius. */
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

    /** Squared distance between the segments p0-p1 and q0-q1. */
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

    private static boolean finite(Crossing c) {
        return Double.isFinite(c.x) && Double.isFinite(c.y) && Double.isFinite(c.z) && Double.isFinite(c.vx)
                && Double.isFinite(c.vy) && Double.isFinite(c.vz);
    }

    static double clamp(double x, double lo, double hi) {
        return x < lo ? lo : (x > hi ? hi : x);
    }
}
