package org.firstinspires.ftc.teamcode.sim.shot;

/**
 * The truth sim's contacts (SHOT-PHYSICS.md 7.3, 7.5, 16.1; SIMULATORS.md 11.2 items 4 and 6; M4-PLAN.md 6): the HIVE's
 * up CELL as rounded rims plus cup walls, ribs, and floor; the FLOWER top ring as a cylinder with its wall-side
 * backstop for the NECTAR lob; and the field tiles.
 * <p>
 * <b>Shapes.</b> Every solid is a core set (a planar convex plate, a segment, or a vertical cylinder arc) swept by a
 * rounding radius {@code rr}: a CELL wall is a plate with a 2 mm rounding, the opening's edges are rims of radius 5 mm
 * [est] (7.3), ribs are 3 mm plates. The ball touches a shape when its center is within {@code r_b + rr} of the core.
 * <p>
 * <b>Bounce as an impulse</b> (11.2 item 4): with restitution e and friction mu (appendix B, P2), the contact grips
 * when {@code mu (1 + e) |v_n| >= (k / (1 + k)) |u|} (u the contact point's sliding speed, k = I / (m r^2) of this
 * ball) and the tangential impulse stops the sliding; otherwise it slides with the friction impulse capped at
 * {@code mu (1 + e) m |v_n|}. Contacts slower than {@link #REST_SPEED_MPS} use e = 0 (resting).
 * <p>
 * <b>Swept test</b> (11.2 item 6): above {@link #SWEEP_SPEED_MPS} (10 m/s), or whenever one step moves the ball farther
 * than the thinnest part in the scene, the contact test sweeps the sphere along the step by conservative advancement
 * (the distance to any set changes by at most the distance moved, so the march can never step over a surface);
 * otherwise only the step's end point is tested and a contact found there is bisected back to its time. Either way the
 * flight is re-integrated to the contact time and the impulse applied there.
 * <p>
 * <b>Scoring.</b> A HIVE shot counts when the ball settles in the cup (inside the prism behind the opening plane and
 * slower than {@link #SETTLE_SPEED_MPS}, or inside for {@link #SETTLE_TIME_S}). A lob counts when the ball center
 * passes down through the bottom of the FLOWER's top ring inside its bore. Nothing allocates per step.
 */
public final class CellContact {
    public static final double SWEEP_SPEED_MPS = 10.0;
    public static final double REST_SPEED_MPS = 0.08;
    public static final double SETTLE_SPEED_MPS = 0.25;
    public static final double SETTLE_TIME_S = 0.40;
    /** CELL rim rounding (SHOT-PHYSICS.md 7.3: radius 5 mm) [est, VERIFY on a real CELL]. */
    public static final double RIM_RADIUS_M = 0.005;
    /** CELL wall plate rounding (a 4 mm wall) [est]. */
    public static final double WALL_RADIUS_M = 0.002;
    /** Rib rounding (a 3 mm rib) [est]. */
    public static final double RIB_RADIUS_M = 0.0015;
    /** FLOWER ring and backstop rounding [est, MEASURE on a real FLOWER]. */
    public static final double FLOWER_EDGE_RADIUS_M = 0.002;
    private static final int MAX_SHAPES = 32;
    private static final int MAX_CONTACTS_PER_STEP = 6;

    // ------------------------------------------------------------------ shapes

    /** A solid: a core set swept by {@link #rr}, with its own e and mu. */
    public abstract static class Shape {
        public double rr;
        public double e;
        public double mu;
        public String name;

        /** Distance from the point to the core set; {@code n} gets the unit normal from the core toward the point. */
        abstract double dist(double x, double y, double z, double[] n);

        /** The thinnest dimension of this solid, m (2 rr for a plate or a rim; infinite for a half-space). */
        double thickness() {
            return 2.0 * rr;
        }
    }

    /** A planar convex plate (at most 8 vertices, in order). */
    public static final class Plate extends Shape {
        final double ox;
        final double oy;
        final double oz;
        final double nx;
        final double ny;
        final double nz;
        final double ax;
        final double ay;
        final double az;
        final double bx;
        final double by;
        final double bz;
        final double[] pu;
        final double[] pv;
        final int count;
        private final double[] vx3;
        private final double[] vy3;
        private final double[] vz3;

        /** Vertices as x0, y0, z0, x1, ... (planar, convex, in order). */
        public Plate(String name, double rr, double e, double mu, double... xyz) {
            this.name = name;
            this.rr = rr;
            this.e = e;
            this.mu = mu;
            count = xyz.length / 3;
            vx3 = new double[count];
            vy3 = new double[count];
            vz3 = new double[count];
            for (int i = 0; i < count; i++) {
                vx3[i] = xyz[3 * i];
                vy3[i] = xyz[3 * i + 1];
                vz3[i] = xyz[3 * i + 2];
            }
            ox = vx3[0];
            oy = vy3[0];
            oz = vz3[0];
            // a = first edge, n = a x (v2 - v0), b = n x a
            double ex = vx3[1] - ox;
            double ey = vy3[1] - oy;
            double ez = vz3[1] - oz;
            double el = Math.sqrt(ex * ex + ey * ey + ez * ez);
            ax = ex / el;
            ay = ey / el;
            az = ez / el;
            double fx = vx3[2] - ox;
            double fy = vy3[2] - oy;
            double fz = vz3[2] - oz;
            double cx = ay * fz - az * fy;
            double cy = az * fx - ax * fz;
            double cz = ax * fy - ay * fx;
            double cl = Math.sqrt(cx * cx + cy * cy + cz * cz);
            nx = cx / cl;
            ny = cy / cl;
            nz = cz / cl;
            bx = ny * az - nz * ay;
            by = nz * ax - nx * az;
            bz = nx * ay - ny * ax;
            pu = new double[count];
            pv = new double[count];
            for (int i = 0; i < count; i++) {
                double dx = vx3[i] - ox;
                double dy = vy3[i] - oy;
                double dz = vz3[i] - oz;
                pu[i] = dx * ax + dy * ay + dz * az;
                pv[i] = dx * bx + dy * by + dz * bz;
            }
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double dx = x - ox;
            double dy = y - oy;
            double dz = z - oz;
            double h = dx * nx + dy * ny + dz * nz;
            double u = dx * ax + dy * ay + dz * az;
            double v = dx * bx + dy * by + dz * bz;
            if (inside2d(u, v)) {
                double s = h >= 0.0 ? 1.0 : -1.0;
                n[0] = s * nx;
                n[1] = s * ny;
                n[2] = s * nz;
                return Math.abs(h);
            }
            double best = Double.MAX_VALUE;
            double qx = 0;
            double qy = 0;
            double qz = 0;
            for (int i = 0; i < count; i++) {
                int j = (i + 1) % count;
                double sx = vx3[j] - vx3[i];
                double sy = vy3[j] - vy3[i];
                double sz = vz3[j] - vz3[i];
                double l2 = sx * sx + sy * sy + sz * sz;
                double t = ((x - vx3[i]) * sx + (y - vy3[i]) * sy + (z - vz3[i]) * sz) / l2;
                t = t < 0 ? 0 : (t > 1 ? 1 : t);
                double cx = vx3[i] + t * sx;
                double cy = vy3[i] + t * sy;
                double cz = vz3[i] + t * sz;
                double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz);
                if (d2 < best) {
                    best = d2;
                    qx = cx;
                    qy = cy;
                    qz = cz;
                }
            }
            double d = Math.sqrt(best);
            if (d > 0) {
                n[0] = (x - qx) / d;
                n[1] = (y - qy) / d;
                n[2] = (z - qz) / d;
            } else {
                n[0] = nx;
                n[1] = ny;
                n[2] = nz;
            }
            return d;
        }

        boolean inside2d(double u, double v) {
            boolean pos = false;
            boolean neg = false;
            for (int i = 0; i < count; i++) {
                int j = (i + 1) % count;
                double c = (pu[j] - pu[i]) * (v - pv[i]) - (pv[j] - pv[i]) * (u - pu[i]);
                if (c > 0) {
                    pos = true;
                } else if (c < 0) {
                    neg = true;
                }
                if (pos && neg) {
                    return false;
                }
            }
            return true;
        }
    }

    /** A rim: a segment swept by a radius. */
    public static final class Rim extends Shape {
        final double x0;
        final double y0;
        final double z0;
        final double sx;
        final double sy;
        final double sz;
        final double l2;

        public Rim(String name, double rr, double e, double mu, double x0, double y0, double z0, double x1, double y1,
                   double z1) {
            this.name = name;
            this.rr = rr;
            this.e = e;
            this.mu = mu;
            this.x0 = x0;
            this.y0 = y0;
            this.z0 = z0;
            sx = x1 - x0;
            sy = y1 - y0;
            sz = z1 - z0;
            l2 = sx * sx + sy * sy + sz * sz;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double t = l2 > 0 ? ((x - x0) * sx + (y - y0) * sy + (z - z0) * sz) / l2 : 0;
            t = t < 0 ? 0 : (t > 1 ? 1 : t);
            double dx = x - (x0 + t * sx);
            double dy = y - (y0 + t * sy);
            double dz = z - (z0 + t * sz);
            double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d > 0) {
                n[0] = dx / d;
                n[1] = dy / d;
                n[2] = dz / d;
            } else {
                n[0] = 0;
                n[1] = 0;
                n[2] = 1;
            }
            return d;
        }
    }

    /**
     * A vertical cylinder wall (radius {@code r} about the axis at (cx, cy), from z0 up to z1), over the azimuth range
     * centered on {@code midRad} with half-width {@code halfRad} (pi = the whole ring). Height z1 = z0 is a thin ring.
     */
    public static final class Tube extends Shape {
        final double cx;
        final double cy;
        final double r;
        final double z0;
        final double z1;
        final double midRad;
        final double halfRad;

        public Tube(String name, double rr, double e, double mu, double cx, double cy, double r, double z0, double z1,
                    double midRad, double halfRad) {
            this.name = name;
            this.rr = rr;
            this.e = e;
            this.mu = mu;
            this.cx = cx;
            this.cy = cy;
            this.r = r;
            this.z0 = z0;
            this.z1 = z1;
            this.midRad = midRad;
            this.halfRad = halfRad;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            double dx = x - cx;
            double dy = y - cy;
            double phi = StrictMath.atan2(dy, dx);
            double dphi = phi - midRad;
            while (dphi > StrictMath.PI) {
                dphi -= 2 * StrictMath.PI;
            }
            while (dphi < -StrictMath.PI) {
                dphi += 2 * StrictMath.PI;
            }
            if (Math.abs(dphi) <= halfRad) {
                double rho = Math.sqrt(dx * dx + dy * dy);
                double zc = z < z0 ? z0 : (z > z1 ? z1 : z);
                double qx;
                double qy;
                if (rho > 0) {
                    qx = cx + r * dx / rho;
                    qy = cy + r * dy / rho;
                } else {
                    qx = cx + r * StrictMath.cos(midRad);
                    qy = cy + r * StrictMath.sin(midRad);
                }
                return unit(x - qx, y - qy, z - zc, n);
            }
            // outside the arc: the nearer end line
            double bestD = Double.MAX_VALUE;
            for (int s = -1; s <= 1; s += 2) {
                double a = midRad + s * halfRad;
                double qx = cx + r * StrictMath.cos(a);
                double qy = cy + r * StrictMath.sin(a);
                double zc = z < z0 ? z0 : (z > z1 ? z1 : z);
                double ddx = x - qx;
                double ddy = y - qy;
                double ddz = z - zc;
                double d = Math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
                if (d < bestD) {
                    bestD = d;
                    unit(ddx, ddy, ddz, n);
                }
            }
            return bestD;
        }
    }

    /** A half-space (the field tiles): signed distance, so a ball below it is pushed back up. */
    public static final class Ground extends Shape {
        final double z0;

        public Ground(double z0, double e, double mu) {
            this.name = "tile";
            this.rr = 0.0;
            this.e = e;
            this.mu = mu;
            this.z0 = z0;
        }

        @Override
        double dist(double x, double y, double z, double[] n) {
            n[0] = 0;
            n[1] = 0;
            n[2] = 1;
            return z - z0;
        }

        @Override
        double thickness() {
            return Double.MAX_VALUE;
        }
    }

    private static double unit(double dx, double dy, double dz, double[] n) {
        double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d > 0) {
            n[0] = dx / d;
            n[1] = dy / d;
            n[2] = dz / d;
        } else {
            n[0] = 0;
            n[1] = 0;
            n[2] = 1;
        }
        return d;
    }

    // ------------------------------------------------------------------ impulse law

    /**
     * Applies one bounce to the ball state {@code s} (9 numbers: position, velocity, spin) against a contact normal n
     * (unit, from the surface toward the ball center). Returns true if it gripped, false if it slid (or did nothing
     * because the ball was leaving).
     *
     * @param k the ball's inertia factor I / (m r^2)
     */
    public static boolean impulse(double[] s, double nx, double ny, double nz, double radiusM, double k, double e,
                                  double mu) {
        double vn = s[3] * nx + s[4] * ny + s[5] * nz;
        if (vn >= 0.0) {
            return false;
        }
        double ee = -vn < REST_SPEED_MPS ? 0.0 : e;
        // contact point at -r n: its velocity v + w x (-r n)
        double rx = -radiusM * nx;
        double ry = -radiusM * ny;
        double rz = -radiusM * nz;
        double cvx = s[3] + (s[7] * rz - s[8] * ry);
        double cvy = s[4] + (s[8] * rx - s[6] * rz);
        double cvz = s[5] + (s[6] * ry - s[7] * rx);
        double cn = cvx * nx + cvy * ny + cvz * nz;
        double ux = cvx - cn * nx;
        double uy = cvy - cn * ny;
        double uz = cvz - cn * nz;
        double u = Math.sqrt(ux * ux + uy * uy + uz * uz);
        double jn = -(1.0 + ee) * vn;                               // per unit mass
        double frac = k / (1.0 + k);
        double jtx;
        double jty;
        double jtz;
        boolean grip = mu * (1.0 + ee) * Math.abs(vn) >= frac * u;
        if (grip) {
            jtx = -frac * ux;
            jty = -frac * uy;
            jtz = -frac * uz;
        } else {
            double cap = mu * (1.0 + ee) * Math.abs(vn) / u;
            jtx = -cap * ux;
            jty = -cap * uy;
            jtz = -cap * uz;
        }
        s[3] += jn * nx + jtx;
        s[4] += jn * ny + jty;
        s[5] += jn * nz + jtz;
        double inv = 1.0 / (k * radiusM * radiusM);
        s[6] += (ry * jtz - rz * jty) * inv;
        s[7] += (rz * jtx - rx * jtz) * inv;
        s[8] += (rx * jty - ry * jtx) * inv;
        return grip;
    }

    // ------------------------------------------------------------------ the scene and the stepper

    private final Shape[] shapes = new Shape[MAX_SHAPES];
    private int shapeCount;
    private double thinnestM = Double.MAX_VALUE;
    /** Force the swept test on every step (V9 comparison); off follows the rule in the class comment. */
    public boolean alwaysSweep;
    /** Turn the swept test off entirely (V9 shows what the end-point test alone misses). */
    public boolean neverSweep;

    // counters
    public int contacts;
    public int grips;
    public int slides;
    public int sweptSteps;
    public double maxContactSpeedMps;
    public String lastShape;
    /** The first shape touched since the counters were reset. */
    public String firstShape;

    private final double[] s0 = new double[9];
    private final double[] nTmp = new double[3];
    private final double[] nHit = new double[3];

    public CellContact add(Shape s) {
        if (shapeCount == MAX_SHAPES) {
            throw new IllegalStateException("too many shapes");
        }
        shapes[shapeCount++] = s;
        double t = s.thickness();
        if (t < thinnestM) {
            thinnestM = t;
        }
        return this;
    }

    public int shapeCount() {
        return shapeCount;
    }

    public Shape shape(int i) {
        return shapes[i];
    }

    public void resetCounters() {
        contacts = 0;
        grips = 0;
        slides = 0;
        sweptSteps = 0;
        maxContactSpeedMps = 0;
        lastShape = null;
        firstShape = null;
    }

    /** Smallest clearance {@code dist - r_b - rr} over the shapes at a point; {@code hit} gets the index. */
    private double clearance(double x, double y, double z, double rb, int[] hit, boolean[] skip) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i < shapeCount; i++) {
            if (skip != null && skip[i]) {
                continue;
            }
            double d = shapes[i].dist(x, y, z, nTmp) - rb - shapes[i].rr;
            if (d < best) {
                best = d;
                if (hit != null) {
                    hit[0] = i;
                }
            }
        }
        return best;
    }

    private final int[] hitIdx = new int[1];
    private final boolean[] touching = new boolean[MAX_SHAPES];

    /** One truth step of {@code h} seconds with contacts. */
    public void advance(TruthFlight f, double h) {
        double rb = f.radiusM();
        double k = f.inertiaFactor();
        double remaining = h;
        for (int c = 0; c < MAX_CONTACTS_PER_STEP && remaining > 1e-12; c++) {
            resolveOverlaps(f, rb, k);
            for (int i = 0; i < shapeCount; i++) {
                touching[i] = shapes[i].dist(f.s[0], f.s[1], f.s[2], nTmp) - rb - shapes[i].rr <= 1e-9;
            }
            f.save(s0);
            double t0 = f.tS;
            double v0 = f.speed();
            f.step(remaining);
            double dx = f.s[0] - s0[0];
            double dy = f.s[1] - s0[1];
            double dz = f.s[2] - s0[2];
            double travel = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double vmax = Math.max(v0, f.speed());
            boolean sweep = !neverSweep && (alwaysSweep || vmax > SWEEP_SPEED_MPS || travel > thinnestM);
            double tc;
            if (sweep) {
                sweptSteps++;
                tc = sweptContact(s0, f.s, travel, rb);
            } else {
                tc = endpointContact(s0, f.s, rb);
            }
            if (tc < 0.0) {
                return;
            }
            f.restore(s0);
            f.tS = t0;
            double hc = tc * remaining;
            if (hc > 0.0) {
                f.step(hc);
            }
            remaining -= hc;
            // the contact: the nearest shape at the contact point
            double cl = clearance(f.s[0], f.s[1], f.s[2], rb, hitIdx, null);
            Shape sh = shapes[hitIdx[0]];
            sh.dist(f.s[0], f.s[1], f.s[2], nHit);
            double vn = f.s[3] * nHit[0] + f.s[4] * nHit[1] + f.s[5] * nHit[2];
            if (cl < 0.0) {
                f.s[0] -= cl * nHit[0];
                f.s[1] -= cl * nHit[1];
                f.s[2] -= cl * nHit[2];
            }
            if (vn < 0.0) {
                bounce(f, sh, nHit, rb, k);
            } else if (hc == 0.0) {
                // touching and not approaching at the start: nothing to resolve, finish the step plainly
                f.step(remaining);
                return;
            }
        }
        if (remaining > 1e-12) {
            f.step(remaining);
        }
    }

    private void bounce(TruthFlight f, Shape sh, double[] n, double rb, double k) {
        double sp = f.speed();
        if (sp > maxContactSpeedMps) {
            maxContactSpeedMps = sp;
        }
        contacts++;
        lastShape = sh.name;
        if (firstShape == null) {
            firstShape = sh.name;
        }
        boolean g = impulse(f.s, n[0], n[1], n[2], rb, k, sh.e, sh.mu);
        if (g) {
            grips++;
        } else {
            slides++;
        }
    }

    /** Pushes the ball out of anything it overlaps and bounces it if it is moving in. */
    private void resolveOverlaps(TruthFlight f, double rb, double k) {
        for (int pass = 0; pass < 3; pass++) {
            boolean any = false;
            for (int i = 0; i < shapeCount; i++) {
                Shape sh = shapes[i];
                double d = sh.dist(f.s[0], f.s[1], f.s[2], nHit) - rb - sh.rr;
                if (d < 0.0) {
                    any = true;
                    f.s[0] -= d * nHit[0];
                    f.s[1] -= d * nHit[1];
                    f.s[2] -= d * nHit[2];
                    double vn = f.s[3] * nHit[0] + f.s[4] * nHit[1] + f.s[5] * nHit[2];
                    if (vn < 0.0) {
                        bounce(f, sh, nHit, rb, k);
                    }
                }
            }
            if (!any) {
                return;
            }
        }
    }

    /** Conservative advancement along the straight step; returns the contact fraction or -1. */
    private double sweptContact(double[] a, double[] b, double travel, double rb) {
        if (travel <= 0.0) {
            return -1.0;
        }
        double t = 0.0;
        for (int it = 0; it < 200; it++) {
            double x = a[0] + t * (b[0] - a[0]);
            double y = a[1] + t * (b[1] - a[1]);
            double z = a[2] + t * (b[2] - a[2]);
            double d = clearance(x, y, z, rb, null, touching);
            if (d <= 1e-7) {
                return t;
            }
            t += d / travel;
            if (t > 1.0) {
                return -1.0;
            }
        }
        return t;
    }

    /** End-point test, then bisection back to the first contact; returns the fraction or -1. */
    private double endpointContact(double[] a, double[] b, double rb) {
        if (clearance(b[0], b[1], b[2], rb, null, touching) > 0.0) {
            return -1.0;
        }
        double lo = 0.0;
        double hi = 1.0;
        for (int it = 0; it < 30; it++) {
            double m = 0.5 * (lo + hi);
            double x = a[0] + m * (b[0] - a[0]);
            double y = a[1] + m * (b[1] - a[1]);
            double z = a[2] + m * (b[2] - a[2]);
            if (clearance(x, y, z, rb, null, touching) > 0.0) {
                lo = m;
            } else {
                hi = m;
            }
        }
        return lo;
    }

    // ------------------------------------------------------------------ the HIVE CELL

    /**
     * One up CELL (SHOT-PHYSICS.md 7.1): the opening is a pentagon in a plane tilted {@code tiltRad} from horizontal,
     * hinged at the lip, leaning toward the pivot plane; the cup is that pentagon extruded {@code depthM} into the HIVE
     * along the inward normal (the cup bottom square to the opening, as 7.1 describes). The rig puts the opening plane
     * through the aim point, the lip where it meets {@code hive.cellLipZ} ({@code ShotRig.fieldCell}, the robot's
     * anchor) [VERIFY on a real CELL]. Two ribs stiffen the underside of the
     * cup floor [est, VERIFY on a real CELL].
     */
    public static final class Cell {
        /** Lip edge midpoint (F). */
        public final double lx;
        public final double ly;
        public final double lz;
        /** Width axis (along the field x). */
        public final double wx;
        public final double wy;
        public final double wz;
        /** Outward normal of the opening (out of the CELL, up). */
        public final double nx;
        public final double ny;
        public final double nz;
        /** Height axis in the opening plane (up, toward the pivot plane). */
        public final double hx;
        public final double hy;
        public final double hz;
        public final double widthM;
        public final double sideM;
        public final double peakM;
        public final double depthM;
        /** The aim point the robot is given (F), used to classify misses. */
        public final double aimX;
        public final double aimY;
        public final double aimZ;
        /** Pentagon in (width, height-above-lip) coordinates. */
        public final double[] polyU = new double[5];
        public final double[] polyH = new double[5];

        /**
         * @param centerX the HIVE's x (the CELL's width center)
         * @param pivotY the pivot plane y
         * @param outSign -1 for the audience-side CELL (out = -y), +1 for the rear-side CELL
         * @param outM lip distance out from the pivot plane
         */
        public Cell(double centerX, double pivotY, int outSign, double outM, double lipZ, double tiltRad,
                    double widthM, double sideM, double peakM, double depthM, double aimX, double aimY, double aimZ) {
            this.widthM = widthM;
            this.sideM = sideM;
            this.peakM = peakM;
            this.depthM = depthM;
            this.aimX = aimX;
            this.aimY = aimY;
            this.aimZ = aimZ;
            lx = centerX;
            ly = pivotY + outSign * outM;
            lz = lipZ;
            wx = 1;
            wy = 0;
            wz = 0;
            double c = StrictMath.cos(tiltRad);
            double s = StrictMath.sin(tiltRad);
            // normal: out and up, (90 - tilt) above horizontal; height axis: up at tilt, toward the pivot plane
            nx = 0;
            ny = outSign * s;
            nz = c;
            hx = 0;
            hy = -outSign * c;
            hz = s;
            polyU[0] = -widthM / 2;
            polyH[0] = 0;
            polyU[1] = widthM / 2;
            polyH[1] = 0;
            polyU[2] = widthM / 2;
            polyH[2] = sideM;
            polyU[3] = 0;
            polyH[3] = peakM;
            polyU[4] = -widthM / 2;
            polyH[4] = sideM;
        }

        /** A point of the opening polygon in F (index i), shifted {@code depth} along the inward normal. */
        void vertex(int i, double depth, double[] out) {
            out[0] = lx + polyU[i] * wx + polyH[i] * hx - depth * nx;
            out[1] = ly + polyU[i] * wy + polyH[i] * hy - depth * ny;
            out[2] = lz + polyU[i] * wz + polyH[i] * hz - depth * nz;
        }

        /** Signed distance of a point in front of the opening plane (positive outside). */
        public double openingDist(double x, double y, double z) {
            return (x - lx) * nx + (y - ly) * ny + (z - lz) * nz;
        }

        /** In-plane coordinates (width, height above the lip) of a point. */
        public double planeU(double x, double y, double z) {
            return (x - lx) * wx + (y - ly) * wy + (z - lz) * wz;
        }

        public double planeH(double x, double y, double z) {
            return (x - lx) * hx + (y - ly) * hy + (z - lz) * hz;
        }

        /** True if (u, h) is inside the pentagon shrunk by {@code margin} (a sphere of that radius fits). */
        public boolean insidePolygon(double u, double h, double margin) {
            for (int i = 0; i < 5; i++) {
                int j = (i + 1) % 5;
                double ex = polyU[j] - polyU[i];
                double ey = polyH[j] - polyH[i];
                double el = Math.sqrt(ex * ex + ey * ey);
                // counter-clockwise polygon: inside is to the left
                double cross = (ex * (h - polyH[i]) - ey * (u - polyU[i])) / el;
                if (cross < margin) {
                    return false;
                }
            }
            return true;
        }

        /** True if the ball center is inside the cup (behind the opening by r_b, inside the prism, above the back). */
        public boolean insideCup(double x, double y, double z, double rb) {
            double d = openingDist(x, y, z);
            if (d > -rb || d < -depthM) {
                return false;
            }
            return insidePolygon(planeU(x, y, z), planeH(x, y, z), 0.0);
        }

        /** Adds the CELL's solids to a scene. */
        public void addTo(CellContact scene, double e, double mu) {
            double[] a = new double[3];
            double[] b = new double[3];
            double[] c2 = new double[3];
            double[] d = new double[3];
            for (int i = 0; i < 5; i++) {
                int j = (i + 1) % 5;
                vertex(i, 0, a);
                vertex(j, 0, b);
                scene.add(new Rim("rim" + i, RIM_RADIUS_M, e, mu, a[0], a[1], a[2], b[0], b[1], b[2]));
                vertex(j, depthM, c2);
                vertex(i, depthM, d);
                String name = i == 0 ? "floor" : (i == 2 || i == 3 ? "roof" + i : "side" + i);
                scene.add(new Plate(name, WALL_RADIUS_M, e, mu, a[0], a[1], a[2], b[0], b[1], b[2],
                        c2[0], c2[1], c2[2], d[0], d[1], d[2]));
            }
            double[] back = new double[15];
            for (int i = 0; i < 5; i++) {
                vertex(i, depthM, a);
                back[3 * i] = a[0];
                back[3 * i + 1] = a[1];
                back[3 * i + 2] = a[2];
            }
            scene.add(new Plate("back", WALL_RADIUS_M, e, mu, back));
            // two ribs under the floor, square to the width axis [est]
            double ribH = 0.03;
            for (int r = -1; r <= 1; r += 2) {
                double u = r * widthM / 4;
                double x0 = lx + u * wx;
                double y0 = ly;
                double z0 = lz;
                double x1 = x0 - depthM * nx;
                double y1 = y0 - depthM * ny;
                double z1 = z0 - depthM * nz;
                // the rib hangs below the floor plate (away from the cup interior: along -h)
                double off = WALL_RADIUS_M + RIB_RADIUS_M;
                scene.add(new Plate("rib" + r, RIB_RADIUS_M, e, mu,
                        x0 - off * hx, y0 - off * hy, z0 - off * hz,
                        x1 - off * hx, y1 - off * hy, z1 - off * hz,
                        x1 - (off + ribH) * hx, y1 - (off + ribH) * hy, z1 - (off + ribH) * hz,
                        x0 - (off + ribH) * hx, y0 - (off + ribH) * hy, z0 - (off + ribH) * hz));
            }
        }
    }

    // ------------------------------------------------------------------ the FLOWER

    /**
     * The FLOWER top ring (SHOT-PHYSICS.md 7.5): a cylinder of inner diameter {@code flower.topOpening} from the ring
     * top down by the ring depth (thin edge when the depth is 0, the conservative continuous inner face), with rounded
     * edges; a bore below it that holds a seated ball; and the wall-side backstop, a half-ring above the top
     * ({@code flower.backstopHeight}, its arc [MEASURE on a real FLOWER]).
     */
    public static final class Flower {
        public final double ax;
        public final double ay;
        public final double topZ;
        public final double innerRadiusM;
        public final double ringDepthM;
        public final double backstopHeightM;
        /** Direction from the axis toward the wall (unit). */
        public final double wallDirRad;

        public Flower(double ax, double ay, double topZ, double innerRadiusM, double ringDepthM,
                      double backstopHeightM, double wallDirRad) {
            this.ax = ax;
            this.ay = ay;
            this.topZ = topZ;
            this.innerRadiusM = innerRadiusM;
            this.ringDepthM = ringDepthM;
            this.backstopHeightM = backstopHeightM;
            this.wallDirRad = wallDirRad;
        }

        /** The ring bottom, below which a ball inside the bore counts. */
        public double ringBottomZ() {
            return topZ - ringDepthM;
        }

        public double radial(double x, double y) {
            double dx = x - ax;
            double dy = y - ay;
            return Math.sqrt(dx * dx + dy * dy);
        }

        public void addTo(CellContact scene, double e, double mu) {
            double rr = FLOWER_EDGE_RADIUS_M;
            double r = innerRadiusM + rr;
            scene.add(new Tube("ring", rr, e, mu, ax, ay, r, ringBottomZ(), topZ, 0.0, StrictMath.PI));
            // the bore below the ring holds a seated ball (to the middle ring) [est]
            scene.add(new Tube("bore", rr, e, mu, ax, ay, r, ringBottomZ() - 0.25, ringBottomZ(), 0.0,
                    StrictMath.PI));
            if (backstopHeightM > 0.0) {
                scene.add(new Tube("backstop", rr, e, mu, ax, ay, r, topZ, topZ + backstopHeightM, wallDirRad,
                        0.5 * StrictMath.PI));
            }
        }
    }

    // ------------------------------------------------------------------ flying a shot to its outcome

    /** Shot outcome codes. */
    public enum Outcome { IN, BOUNCED_OUT, SHORT, LONG, LEFT, RIGHT, HIGH, LOW, FLOOR, TIMEOUT }

    /** What happened to one ball. */
    public static final class Result {
        public boolean made;
        public Outcome outcome;
        /** The first crossing of the opening plane (or the ring top, for the lob). */
        public boolean crossed;
        public double crossX;
        public double crossY;
        public double crossZ;
        public double crossT;
        public double crossVx;
        public double crossVy;
        public double crossVz;
        /** Crossing offsets from the aim point in the opening plane: lateral (width) and vertical (height axis). */
        public double latM;
        public double vertM;
        public boolean crossedInside;
        public int contacts;
        public double endT;

        void clear() {
            made = false;
            outcome = Outcome.TIMEOUT;
            crossed = false;
            crossedInside = false;
            latM = 0;
            vertM = 0;
            contacts = 0;
        }
    }

    /**
     * Flies the ball in {@code f} (state at release) at the truth step into a scene holding {@code cell} until it
     * settles in the cup, lands on the tiles away from it, or {@code maxS} passes.
     */
    public Result flyCell(TruthFlight f, Cell cell, double maxS, Result out) {
        out.clear();
        resetCounters();
        double rb = f.radiusM();
        double prevD = cell.openingDist(f.s[0], f.s[1], f.s[2]);
        double insideSince = -1;
        boolean everInside = false;
        while (f.tS < maxS) {
            advance(f, TruthFlight.STEP_S);
            double x = f.s[0];
            double y = f.s[1];
            double z = f.s[2];
            double d = cell.openingDist(x, y, z);
            if (!out.crossed && prevD > 0.0 && d <= 0.0) {
                out.crossed = true;
                out.crossX = x;
                out.crossY = y;
                out.crossZ = z;
                out.crossT = f.tS;
                out.crossVx = f.s[3];
                out.crossVy = f.s[4];
                out.crossVz = f.s[5];
                double u = cell.planeU(x, y, z);
                double h = cell.planeH(x, y, z);
                out.latM = u - cell.planeU(cell.aimX, cell.aimY, cell.aimZ);
                out.vertM = h - cell.planeH(cell.aimX, cell.aimY, cell.aimZ);
                out.crossedInside = cell.insidePolygon(u, h, 0.0);
            }
            prevD = d;
            if (cell.insideCup(x, y, z, rb)) {
                everInside = true;
                if (insideSince < 0) {
                    insideSince = f.tS;
                }
                if (f.speed() < SETTLE_SPEED_MPS || f.tS - insideSince > SETTLE_TIME_S) {
                    out.made = true;
                    out.outcome = Outcome.IN;
                    break;
                }
            } else {
                insideSince = -1;
            }
            if (z < rb + 0.002 && f.s[5] <= 0.05) {
                out.outcome = everInside ? Outcome.BOUNCED_OUT : classifyMiss(out, cell);
                break;
            }
        }
        if (!out.made && out.outcome == Outcome.TIMEOUT && everInside) {
            out.made = true;                                       // still inside the cup at the time limit
            out.outcome = Outcome.IN;
        }
        out.contacts = contacts;
        out.endT = f.tS;
        return out;
    }

    private static Outcome classifyMiss(Result r, Cell cell) {
        if (!r.crossed) {
            return Outcome.SHORT;
        }
        if (r.crossedInside) {
            return Outcome.BOUNCED_OUT;
        }
        double u = cell.planeU(r.crossX, r.crossY, r.crossZ);
        double h = cell.planeH(r.crossX, r.crossY, r.crossZ);
        double ex = Math.abs(u) - cell.widthM / 2;
        if (h < 0) {
            return ex > -h ? (u > 0 ? Outcome.RIGHT : Outcome.LEFT) : Outcome.LOW;
        }
        if (h > cell.sideM) {
            return ex > 0 ? (u > 0 ? Outcome.RIGHT : Outcome.LEFT) : Outcome.HIGH;
        }
        return u > 0 ? Outcome.RIGHT : Outcome.LEFT;
    }

    /**
     * Flies a lob into a scene holding {@code flower}: made when the ball center passes down through the ring bottom
     * inside the bore. Crossing = the first descent through the ring top plane.
     */
    public Result flyFlower(TruthFlight f, Flower flower, double maxS, Result out) {
        out.clear();
        resetCounters();
        double rb = f.radiusM();
        double prevZ = f.s[2];
        while (f.tS < maxS) {
            advance(f, TruthFlight.STEP_S);
            double x = f.s[0];
            double y = f.s[1];
            double z = f.s[2];
            if (!out.crossed && prevZ > flower.topZ && z <= flower.topZ) {
                out.crossed = true;
                out.crossX = x;
                out.crossY = y;
                out.crossZ = z;
                out.crossT = f.tS;
                out.crossVx = f.s[3];
                out.crossVy = f.s[4];
                out.crossVz = f.s[5];
                out.latM = flower.radial(x, y);
                out.crossedInside = out.latM < flower.innerRadiusM;
            }
            prevZ = z;
            if (z < flower.ringBottomZ() - rb && flower.radial(x, y) < flower.innerRadiusM) {
                out.made = true;
                out.outcome = Outcome.IN;
                break;
            }
            if (z < rb + 0.002 && f.s[5] <= 0.05) {
                out.outcome = Outcome.FLOOR;
                break;
            }
        }
        out.contacts = contacts;
        out.endT = f.tS;
        return out;
    }
}
