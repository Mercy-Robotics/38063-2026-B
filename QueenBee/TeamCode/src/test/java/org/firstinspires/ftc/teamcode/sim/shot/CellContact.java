package org.firstinspires.ftc.teamcode.sim.shot;

/**
 * The truth sim's contacts: the HIVE's up CELL, the FLOWER top ring with its backstop, and the field tiles. <p> Every
 * solid is a core set (plate, segment, or cylinder arc) swept by a rounding radius {@code rr}; the ball touches it when
 * its center is within {@code r_b + rr} of the core. A bounce is one impulse with restitution e and friction mu. Fast
 * balls ({@link #SWEEP_SPEED_MPS}), or steps longer than the thinnest part, use a swept test so they cannot tunnel.
 * Nothing allocates per step.
 */
public final class CellContact {
    public static final double SWEEP_SPEED_MPS = 10.0;
    public static final double REST_SPEED_MPS = 0.08;
    public static final double SETTLE_SPEED_MPS = 0.25;
    public static final double SETTLE_TIME_S = 0.40;
    /** CELL rim rounding (m) [est, VERIFY on a real CELL]. */
    public static final double RIM_RADIUS_M = 0.005;
    /** A 4 mm wall [est]. */
    public static final double WALL_RADIUS_M = 0.002;
    /** A 3 mm rib [est]. */
    public static final double RIB_RADIUS_M = 0.0015;
    /** FLOWER ring and backstop rounding (m) [est, MEASURE on a real FLOWER]. */
    public static final double FLOWER_EDGE_RADIUS_M = 0.002;
    private static final int MAX_SHAPES = 32;
    private static final int MAX_CONTACTS_PER_STEP = 6;

    /**
     * One bounce of the ball state {@code s} (position, velocity, spin) against a unit normal n toward the ball center.
     * True if it gripped, false if it slid or was leaving. {@code k} is the inertia factor I / (m r^2).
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

    private final ContactShape[] shapes = new ContactShape[MAX_SHAPES];
    private int shapeCount;
    private double thinnestM = Double.MAX_VALUE;
    /** Sweep every step. */
    public boolean alwaysSweep;
    /** Never sweep: only the end-point test. */
    public boolean neverSweep;

    public int contacts;
    public int grips;
    public int slides;
    public int sweptSteps;
    public double maxContactSpeedMps;
    public String lastShape;
    /** The first shape touched since the last reset. */
    public String firstShape;

    private final double[] s0 = new double[9];
    private final double[] nTmp = new double[3];
    private final double[] nHit = new double[3];

    public CellContact add(ContactShape s) {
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

    public ContactShape shape(int i) {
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
            double cl = clearance(f.s[0], f.s[1], f.s[2], rb, hitIdx, null);
            ContactShape sh = shapes[hitIdx[0]];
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
                // touching but not approaching: finish the step plainly
                f.step(remaining);
                return;
            }
        }
        if (remaining > 1e-12) {
            f.step(remaining);
        }
    }

    private void bounce(TruthFlight f, ContactShape sh, double[] n, double rb, double k) {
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
                ContactShape sh = shapes[i];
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

    /** Conservative advancement along the straight step; the contact fraction or -1. */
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

    /** End-point test, then bisection back to the first contact; the fraction or -1. */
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

    /**
     * One up CELL: a pentagonal opening tilted {@code tiltRad} from horizontal, hinged at the lip and leaning toward
     * the pivot plane; the cup is that pentagon extruded {@code depthM} along the inward normal, with two ribs under
     * its floor [est, VERIFY on a real CELL]. All in the field frame F.
     */
    public static final class Cell {
        public final double lx;
        public final double ly;
        public final double lz;
        /** Width axis (along the field x). */
        public final double wx;
        public final double wy;
        public final double wz;
        public final double nx;
        public final double ny;
        public final double nz;
        /** In the opening plane, up and toward the pivot plane. */
        public final double hx;
        public final double hy;
        public final double hz;
        public final double widthM;
        public final double sideM;
        public final double peakM;
        public final double depthM;
        public final double aimX;
        public final double aimY;
        public final double aimZ;
        /** (width, height above the lip) coordinates. */
        public final double[] polyU = new double[5];
        public final double[] polyH = new double[5];

        /**
         * {@code outSign} is -1 for the audience-side CELL and +1 for the rear one; {@code outM} is the lip's distance
         * out from the pivot plane at {@code pivotY}.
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

        /** Opening corner i in F, shifted {@code depth} along the inward normal. */
        void vertex(int i, double depth, double[] out) {
            out[0] = lx + polyU[i] * wx + polyH[i] * hx - depth * nx;
            out[1] = ly + polyU[i] * wy + polyH[i] * hy - depth * ny;
            out[2] = lz + polyU[i] * wz + polyH[i] * hz - depth * nz;
        }

        /** Signed distance in front of the opening plane (positive outside). */
        public double openingDist(double x, double y, double z) {
            return (x - lx) * nx + (y - ly) * ny + (z - lz) * nz;
        }

        /** (width, height above the lip) of a point. */
        public double planeU(double x, double y, double z) {
            return (x - lx) * wx + (y - ly) * wy + (z - lz) * wz;
        }

        public double planeH(double x, double y, double z) {
            return (x - lx) * hx + (y - ly) * hy + (z - lz) * hz;
        }

        /** True if (u, h) is inside the pentagon shrunk by {@code margin}. */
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

        /** True if a ball center is inside the cup. */
        public boolean insideCup(double x, double y, double z, double rb) {
            double d = openingDist(x, y, z);
            if (d > -rb || d < -depthM) {
                return false;
            }
            return insidePolygon(planeU(x, y, z), planeH(x, y, z), 0.0);
        }

        public void addTo(CellContact scene, double e, double mu) {
            double[] a = new double[3];
            double[] b = new double[3];
            double[] c2 = new double[3];
            double[] d = new double[3];
            for (int i = 0; i < 5; i++) {
                int j = (i + 1) % 5;
                vertex(i, 0, a);
                vertex(j, 0, b);
                scene.add(new ContactShape.Rim("rim" + i, RIM_RADIUS_M, e, mu, a[0], a[1], a[2], b[0], b[1], b[2]));
                vertex(j, depthM, c2);
                vertex(i, depthM, d);
                String name = i == 0 ? "floor" : (i == 2 || i == 3 ? "roof" + i : "side" + i);
                scene.add(new ContactShape.Plate(name, WALL_RADIUS_M, e, mu, a[0], a[1], a[2], b[0], b[1], b[2],
                        c2[0], c2[1], c2[2], d[0], d[1], d[2]));
            }
            double[] back = new double[15];
            for (int i = 0; i < 5; i++) {
                vertex(i, depthM, a);
                back[3 * i] = a[0];
                back[3 * i + 1] = a[1];
                back[3 * i + 2] = a[2];
            }
            scene.add(new ContactShape.Plate("back", WALL_RADIUS_M, e, mu, back));
            double ribH = 0.03;
            for (int r = -1; r <= 1; r += 2) {
                double u = r * widthM / 4;
                double x0 = lx + u * wx;
                double y0 = ly;
                double z0 = lz;
                double x1 = x0 - depthM * nx;
                double y1 = y0 - depthM * ny;
                double z1 = z0 - depthM * nz;
                // hangs below the floor plate, along -h
                double off = WALL_RADIUS_M + RIB_RADIUS_M;
                scene.add(new ContactShape.Plate("rib" + r, RIB_RADIUS_M, e, mu,
                        x0 - off * hx, y0 - off * hy, z0 - off * hz,
                        x1 - off * hx, y1 - off * hy, z1 - off * hz,
                        x1 - (off + ribH) * hx, y1 - (off + ribH) * hy, z1 - (off + ribH) * hz,
                        x0 - (off + ribH) * hx, y0 - (off + ribH) * hy, z0 - (off + ribH) * hz));
            }
        }
    }

    /**
     * The FLOWER top ring (a thin edge when the depth is 0), a bore below it that holds a seated ball, and the
     * wall-side backstop, a half-ring above the top [arc: MEASURE on a real FLOWER].
     */
    public static final class Flower {
        public final double ax;
        public final double ay;
        public final double topZ;
        public final double innerRadiusM;
        public final double ringDepthM;
        public final double backstopHeightM;
        /** Unit direction from the axis toward the wall. */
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
            scene.add(new ContactShape.Tube("ring", rr, e, mu, ax, ay, r, ringBottomZ(), topZ, 0.0, StrictMath.PI));
            // the bore below the ring holds a seated ball [est]
            scene.add(new ContactShape.Tube("bore", rr, e, mu, ax, ay, r, ringBottomZ() - 0.25, ringBottomZ(), 0.0,
                    StrictMath.PI));
            if (backstopHeightM > 0.0) {
                scene.add(new ContactShape.Tube("backstop", rr, e, mu, ax, ay, r, topZ, topZ + backstopHeightM, wallDirRad,
                        0.5 * StrictMath.PI));
            }
        }
    }

    public enum Outcome { IN, BOUNCED_OUT, SHORT, LONG, LEFT, RIGHT, HIGH, LOW, FLOOR, TIMEOUT }

    public static final class Result {
        public boolean made;
        public Outcome outcome;
        /** The first crossing of the opening plane, or of the ring top for the lob. */
        public boolean crossed;
        public double crossX;
        public double crossY;
        public double crossZ;
        public double crossT;
        public double crossVx;
        public double crossVy;
        public double crossVz;
        /** Crossing offsets from the aim point in the opening plane (m). */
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

    /** Flies {@code f} until it settles in the cup, lands elsewhere, or {@code maxS} passes. */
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
            out.made = true;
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

    /** Flies a lob: made when the ball center passes down through the ring bottom inside the bore. */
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
