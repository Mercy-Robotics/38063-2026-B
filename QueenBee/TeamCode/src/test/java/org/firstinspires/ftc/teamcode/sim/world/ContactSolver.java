package org.firstinspires.ftc.teamcode.sim.world;

/**
 * A 2D rigid-body contact solver: oriented boxes (robots, HIVE legs and foot bars), static circles (FLOWER pipes), and the
 * four walls as half-planes; sequential impulses with Coulomb friction and restitution, then a position projection that
 * removes the overlap without adding energy. A solve allocates nothing.
 * <p>
 * Per physics step: {@link #keep} the static bodies, add the rest, then {@link #detect}, {@link #solveVelocities}, and
 * {@link #solvePositions}. The contacts of the velocity phase stay in the {@code report} arrays.
 * <p>
 * Field frame, m, rad, m/s, and rad/s. Normals point from body A to body B; a wall is always A, with a negative id.
 */
public final class ContactSolver {
    private static final int MAX_BODIES = 24;
    private static final int MAX_CONTACTS = 128;
    /** x = 0 (the red alliance wall), x = size, y = 0 (the audience wall), y = size. */
    private static final int WALL_X0 = -1;
    private static final int WALL_XS = -2;
    private static final int WALL_Y0 = -3;
    private static final int WALL_YS = -4;

    // material and solver settings: estimates until measured
    /** Robot-robot and robot-element restitution. */
    public double restitution = 0.1;
    /** Body-body friction coefficient. */
    public double friction = 0.4;
    /** Body-wall friction coefficient. */
    public double wallFriction = 0.3;
    /** Approach speeds under this bounce with no restitution (m/s): resting contact never jitters. */
    public double restitutionThresholdMps = 0.25;
    private static final int VELOCITY_ITERATIONS = 8;
    private static final int POSITION_ITERATIONS = 3;
    /** Overlap left alone (m). */
    private static final double SLOP_M = 0.0005;
    /** Share of the overlap one position iteration removes. */
    private static final double POSITION_FACTOR = 0.8;
    /** Most correction per contact per iteration (m). */
    private static final double MAX_CORRECTION_M = 0.02;
    private final double fieldSizeM;

    // bodies
    public int n;
    private final boolean[] circle = new boolean[MAX_BODIES];
    public final double[] x = new double[MAX_BODIES];
    public final double[] y = new double[MAX_BODIES];
    public final double[] th = new double[MAX_BODIES];
    public final double[] vx = new double[MAX_BODIES];
    public final double[] vy = new double[MAX_BODIES];
    public final double[] w = new double[MAX_BODIES];
    public final double[] invM = new double[MAX_BODIES];
    private final double[] invI = new double[MAX_BODIES];
    public final double[] hx = new double[MAX_BODIES];
    private final double[] hy = new double[MAX_BODIES];
    private final double[] r = new double[MAX_BODIES];
    /** The position correction the last {@link #solvePositions} applied to each body (m, m, rad). */
    public final double[] corrX = new double[MAX_BODIES];
    public final double[] corrY = new double[MAX_BODIES];
    public final double[] corrTh = new double[MAX_BODIES];
    /** Cached cos and sin of each body's heading (refreshed by {@link #detect}). */
    private final double[] cs = new double[MAX_BODIES];
    private final double[] sn = new double[MAX_BODIES];

    // working contacts
    private int contacts;
    private final int[] ca = new int[MAX_CONTACTS];
    private final int[] cb = new int[MAX_CONTACTS];
    private final double[] cnx = new double[MAX_CONTACTS];
    private final double[] cny = new double[MAX_CONTACTS];
    private final double[] cpx = new double[MAX_CONTACTS];
    private final double[] cpy = new double[MAX_CONTACTS];
    private final double[] cdepth = new double[MAX_CONTACTS];
    private final double[] cjn = new double[MAX_CONTACTS];
    private final double[] cjt = new double[MAX_CONTACTS];
    private final double[] cbias = new double[MAX_CONTACTS];
    private final double[] ckn = new double[MAX_CONTACTS];
    private final double[] ckt = new double[MAX_CONTACTS];
    private final double[] cmu = new double[MAX_CONTACTS];
    /** Softness of a spring contact (1/kg; 0: rigid). */
    private final double[] cgam = new double[MAX_CONTACTS];
    private int springs;
    /** Contacts dropped because the table was full. */
    public long overflow;

    // the velocity phase's contacts, kept for the event log
    public int reportCount;
    public final int[] reportA = new int[MAX_CONTACTS];
    public final int[] reportB = new int[MAX_CONTACTS];
    public final double[] reportNx = new double[MAX_CONTACTS];
    public final double[] reportNy = new double[MAX_CONTACTS];
    public final double[] reportDepth = new double[MAX_CONTACTS];
    /** Approach speed along the normal before the solve (m/s, 0 when separating). */
    public final double[] reportImpactMps = new double[MAX_CONTACTS];

    // scratch for contact points
    private final double[] px4 = new double[8];
    private final double[] py4 = new double[8];
    private final double[] d4 = new double[8];

    public ContactSolver(double fieldSizeM) {
        this.fieldSizeM = fieldSizeM;
    }

    /** Keeps the first {@code count} bodies (the static ones) and removes the rest. */
    public void keep(int count) {
        n = count;
    }

    /** Adds an oriented box; {@code massKg <= 0} makes it static. Returns its index. */
    public int addBox(double cx, double cy, double heading, double halfX, double halfY, double massKg,
                      double inertiaKgM2) {
        int i = n++;
        circle[i] = false;
        set(i, cx, cy, heading);
        hx[i] = halfX;
        hy[i] = halfY;
        r[i] = Math.sqrt(halfX * halfX + halfY * halfY);
        invM[i] = massKg > 0.0 ? 1.0 / massKg : 0.0;
        invI[i] = massKg > 0.0 && inertiaKgM2 > 0.0 ? 1.0 / inertiaKgM2 : 0.0;
        return i;
    }

    /** Adds a static circle. */
    public void addCircle(double cx, double cy, double radius) {
        int i = n++;
        circle[i] = true;
        set(i, cx, cy, 0.0);
        r[i] = radius;
        invM[i] = 0.0;
        invI[i] = 0.0;
    }

    private void set(int i, double cx, double cy, double heading) {
        x[i] = cx;
        y[i] = cy;
        th[i] = heading;
        vx[i] = 0.0;
        vy[i] = 0.0;
        w[i] = 0.0;
        corrX[i] = 0.0;
        corrY[i] = 0.0;
        corrTh[i] = 0.0;
    }

    /** Total kinetic energy (J). */
    public double kineticEnergy() {
        double e = 0.0;
        for (int i = 0; i < n; i++) {
            if (invM[i] > 0.0) {
                e += 0.5 * (vx[i] * vx[i] + vy[i] * vy[i]) / invM[i];
            }
            if (invI[i] > 0.0) {
                e += 0.5 * w[i] * w[i] / invI[i];
            }
        }
        return e;
    }

    /** Finds every contact among the bodies and with the walls (fills the working table). */
    public void detect() {
        contacts = 0;
        springs = 0;
        for (int i = 0; i < n; i++) {
            cs[i] = StrictMath.cos(th[i]);
            sn[i] = StrictMath.sin(th[i]);
        }
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                if (invM[i] == 0.0 && invM[j] == 0.0) {
                    continue;
                }
                double dx = x[j] - x[i];
                double dy = y[j] - y[i];
                double rr = r[i] + r[j];
                if (dx * dx + dy * dy > rr * rr) {
                    continue;
                }
                if (circle[i]) {
                    boxCircle(j, i, true);
                } else if (circle[j]) {
                    boxCircle(i, j, false);
                } else {
                    boxBox(i, j);
                }
            }
        }
        for (int i = 0; i < n; i++) {
            if (invM[i] > 0.0) {
                wallContacts(i);
            }
        }
    }

    private void add(int a, int b, double nx, double ny, double px, double py, double depth, double mu) {
        if (contacts >= MAX_CONTACTS) {
            overflow++;
            return;
        }
        int k = contacts++;
        ca[k] = a;
        cb[k] = b;
        cnx[k] = nx;
        cny[k] = ny;
        cpx[k] = px;
        cpy[k] = py;
        cdepth[k] = depth;
        cmu[k] = mu;
        cgam[k] = 0.0;
    }

    /**
     * After {@link #detect}: a ball held against something presses on body {@code b} at (px, py) like a spring of
     * {@code stiffness} (N/m) squashed by {@code depth}, with the loss of restitution {@code cor}; no friction, it rolls.
     */
    public void addSpring(int b, double nx, double ny, double px, double py, double depth, double stiffness, double cor,
                          double h) {
        if (contacts >= MAX_CONTACTS) {
            overflow++;
            return;
        }
        double ln = -StrictMath.log(cor);
        double c = 2.0 * ln / Math.sqrt(Math.PI * Math.PI + ln * ln) * Math.sqrt(stiffness / invM[b]);
        int k = contacts;
        add(WALL_X0, b, nx, ny, px, py, depth, 0.0);
        cgam[k] = 1.0 / (h * (c + h * stiffness));
        cbias[k] = depth * stiffness / (c + h * stiffness);
        springs++;
    }

    private boolean inBox(int k, double px, double py, double tol) {
        double dx = px - x[k];
        double dy = py - y[k];
        double lx = cs[k] * dx + sn[k] * dy;
        double ly = -sn[k] * dx + cs[k] * dy;
        return Math.abs(lx) <= hx[k] + tol && Math.abs(ly) <= hy[k] + tol;
    }

    /** Support half-extent of box {@code k} along the unit direction (ux, uy). */
    private double support(int k, double ux, double uy) {
        return hx[k] * Math.abs(cs[k] * ux + sn[k] * uy) + hy[k] * Math.abs(-sn[k] * ux + cs[k] * uy);
    }

    private void boxBox(int a, int b) {
        double dx = x[b] - x[a];
        double dy = y[b] - y[a];
        double best = Double.POSITIVE_INFINITY;
        double nx = 1.0;
        double ny = 0.0;
        for (int axis = 0; axis < 4; axis++) {
            int k = axis < 2 ? a : b;
            double ux = (axis & 1) == 0 ? cs[k] : -sn[k];
            double uy = (axis & 1) == 0 ? sn[k] : cs[k];
            double dist = dx * ux + dy * uy;
            double overlap = support(a, ux, uy) + support(b, ux, uy) - Math.abs(dist);
            if (overlap <= 0.0) {
                return;
            }
            if (overlap < best) {
                best = overlap;
                double sgn = dist < 0.0 ? -1.0 : 1.0;
                nx = ux * sgn;
                ny = uy * sgn;
            }
        }
        double sa = support(a, nx, ny);
        double sb = support(b, nx, ny);
        int m = 0;
        // b's corners inside a, then a's corners inside b
        for (int pass = 0; pass < 2; pass++) {
            int k = pass == 0 ? b : a;
            int o = pass == 0 ? a : b;
            for (int c = 0; c < 4; c++) {
                double lx = (c & 1) == 0 ? -hx[k] : hx[k];
                double ly = (c & 2) == 0 ? -hy[k] : hy[k];
                double vxw = x[k] + cs[k] * lx - sn[k] * ly;
                double vyw = y[k] + sn[k] * lx + cs[k] * ly;
                if (!inBox(o, vxw, vyw, 1e-9)) {
                    continue;
                }
                double depth = pass == 0 ? sa - ((vxw - x[a]) * nx + (vyw - y[a]) * ny)
                        : sb + ((vxw - x[b]) * nx + (vyw - y[b]) * ny);
                if (depth <= 0.0) {
                    continue;
                }
                px4[m] = vxw;
                py4[m] = vyw;
                d4[m] = Math.min(depth, best);
                m++;
            }
        }
        if (m == 0) {
            // edge-on overlap with no corner inside: one point between the faces
            double px = x[a] + nx * (sa - 0.5 * best);
            double py = y[a] + ny * (sa - 0.5 * best);
            add(a, b, nx, ny, px, py, best, friction);
            return;
        }
        // keep the two deepest points
        for (int keep = 0; keep < 2 && keep < m; keep++) {
            int bi = keep;
            for (int i = keep + 1; i < m; i++) {
                if (d4[i] > d4[bi]) {
                    bi = i;
                }
            }
            double tx = px4[keep];
            double ty = py4[keep];
            double td = d4[keep];
            px4[keep] = px4[bi];
            py4[keep] = py4[bi];
            d4[keep] = d4[bi];
            px4[bi] = tx;
            py4[bi] = ty;
            d4[bi] = td;
            add(a, b, nx, ny, px4[keep], py4[keep], d4[keep], friction);
        }
    }

    /** Box {@code a} against circle {@code c}; {@code flip}: the circle is body A of the contact. */
    private void boxCircle(int a, int c, boolean flip) {
        double dx = x[c] - x[a];
        double dy = y[c] - y[a];
        double lx = cs[a] * dx + sn[a] * dy;
        double ly = -sn[a] * dx + cs[a] * dy;
        double qx = Math.max(-hx[a], Math.min(hx[a], lx));
        double qy = Math.max(-hy[a], Math.min(hy[a], ly));
        double ex = lx - qx;
        double ey = ly - qy;
        double d2 = ex * ex + ey * ey;
        double nlx;
        double nly;
        double depth;
        if (d2 > 1e-18) {
            double dist = Math.sqrt(d2);
            if (dist >= r[c]) {
                return;
            }
            nlx = ex / dist;
            nly = ey / dist;
            depth = r[c] - dist;
        } else {
            // the center is inside the box: out along the nearest face
            double penX = hx[a] - Math.abs(lx);
            double penY = hy[a] - Math.abs(ly);
            if (penX < penY) {
                nlx = lx < 0.0 ? -1.0 : 1.0;
                nly = 0.0;
                depth = r[c] + penX;
            } else {
                nlx = 0.0;
                nly = ly < 0.0 ? -1.0 : 1.0;
                depth = r[c] + penY;
            }
            qx = lx;
            qy = ly;
        }
        double nx = cs[a] * nlx - sn[a] * nly;
        double ny = sn[a] * nlx + cs[a] * nly;
        double px = x[a] + cs[a] * qx - sn[a] * qy;
        double py = y[a] + sn[a] * qx + cs[a] * qy;
        if (flip) {
            add(c, a, -nx, -ny, px, py, depth, friction);
        } else {
            add(a, c, nx, ny, px, py, depth, friction);
        }
    }

    private void wallContacts(int i) {
        double[] w = org.firstinspires.ftc.teamcode.sim.SimTruth.wall;
        for (int c = 0; c < 4; c++) {
            double lx = (c & 1) == 0 ? -hx[i] : hx[i];
            double ly = (c & 2) == 0 ? -hy[i] : hy[i];
            double px = x[i] + cs[i] * lx - sn[i] * ly;
            double py = y[i] + sn[i] * lx + cs[i] * ly;
            if (px < w[0]) {
                add(WALL_X0, i, 1.0, 0.0, px, py, w[0] - px, wallFriction);
            } else if (px > w[1]) {
                add(WALL_XS, i, -1.0, 0.0, px, py, px - w[1], wallFriction);
            }
            if (py < w[2]) {
                add(WALL_Y0, i, 0.0, 1.0, px, py, w[2] - py, wallFriction);
            } else if (py > w[3]) {
                add(WALL_YS, i, 0.0, -1.0, px, py, py - w[3], wallFriction);
            }
        }
    }

    private double invMass(int k) {
        return k < 0 ? 0.0 : invM[k];
    }

    private double invInertia(int k) {
        return k < 0 ? 0.0 : invI[k];
    }

    /** Sequential impulses over the detected contacts; saves the report. */
    public void solveVelocities() {
        for (int k = 0; k < contacts; k++) {
            int a = ca[k];
            int b = cb[k];
            double nx = cnx[k];
            double ny = cny[k];
            double rax = a < 0 ? 0.0 : cpx[k] - x[a];
            double ray = a < 0 ? 0.0 : cpy[k] - y[a];
            double rbx = cpx[k] - x[b];
            double rby = cpy[k] - y[b];
            double ran = rax * ny - ray * nx;
            double rbn = rbx * ny - rby * nx;
            double rat = rax * nx + ray * ny; // r x t with t = (-ny, nx)
            double rbt = rbx * nx + rby * ny;
            double ma = invMass(a);
            double mb = invMass(b);
            double ia = invInertia(a);
            double ib = invInertia(b);
            ckn[k] = ma + mb + ia * ran * ran + ib * rbn * rbn;
            ckt[k] = ma + mb + ia * rat * rat + ib * rbt * rbt;
            double vn = relNormal(k);
            if (cgam[k] == 0.0) {
                cbias[k] = vn < -restitutionThresholdMps ? -restitution * vn : 0.0;
            }
            cjn[k] = 0.0;
            cjt[k] = 0.0;
            reportImpactMps[k] = vn < 0.0 ? -vn : 0.0;
        }
        for (int it = 0; it < VELOCITY_ITERATIONS; it++) {
            for (int k = 0; k < contacts; k++) {
                if (ckn[k] <= 0.0) {
                    continue;
                }
                double nx = cnx[k];
                double ny = cny[k];
                double vn = relNormal(k);
                double dj = (cbias[k] - vn - cgam[k] * cjn[k]) / (ckn[k] + cgam[k]);
                double jn = Math.max(cjn[k] + dj, 0.0);
                dj = jn - cjn[k];
                cjn[k] = jn;
                impulse(k, dj * nx, dj * ny);
                double tx = -ny;
                double ty = nx;
                double vt = relTangent(k);
                double djt = ckt[k] > 0.0 ? -vt / ckt[k] : 0.0;
                double maxT = cmu[k] * cjn[k];
                double jt = Math.max(-maxT, Math.min(maxT, cjt[k] + djt));
                djt = jt - cjt[k];
                cjt[k] = jt;
                impulse(k, djt * tx, djt * ty);
            }
        }
        reportCount = contacts - springs;                // the springs come last, and are not robot contacts
        for (int k = 0; k < reportCount; k++) {
            reportA[k] = ca[k];
            reportB[k] = cb[k];
            reportNx[k] = cnx[k];
            reportNy[k] = cny[k];
            reportDepth[k] = cdepth[k];
        }
    }

    private double relNormal(int k) {
        return relVel(k, cnx[k], cny[k]);
    }

    private double relTangent(int k) {
        return relVel(k, -cny[k], cnx[k]);
    }

    /** (v_B at the point - v_A at the point) . (ux, uy). */
    private double relVel(int k, double ux, double uy) {
        int a = ca[k];
        int b = cb[k];
        double rbx = cpx[k] - x[b];
        double rby = cpy[k] - y[b];
        double vbx = vx[b] - w[b] * rby;
        double vby = vy[b] + w[b] * rbx;
        double vax = 0.0;
        double vay = 0.0;
        if (a >= 0) {
            double rax = cpx[k] - x[a];
            double ray = cpy[k] - y[a];
            vax = vx[a] - w[a] * ray;
            vay = vy[a] + w[a] * rax;
        }
        return (vbx - vax) * ux + (vby - vay) * uy;
    }

    /** Applies impulse (px, py) to B at the contact point and its opposite to A. */
    private void impulse(int k, double px, double py) {
        int a = ca[k];
        int b = cb[k];
        double rbx = cpx[k] - x[b];
        double rby = cpy[k] - y[b];
        vx[b] += invM[b] * px;
        vy[b] += invM[b] * py;
        w[b] += invI[b] * (rbx * py - rby * px);
        if (a >= 0) {
            double rax = cpx[k] - x[a];
            double ray = cpy[k] - y[a];
            vx[a] -= invM[a] * px;
            vy[a] -= invM[a] * py;
            w[a] -= invI[a] * (rax * py - ray * px);
        }
    }

    /** Removes the overlap by projection (re-detecting each iteration) and records each body's correction. */
    public void solvePositions() {
        for (int i = 0; i < n; i++) {
            corrX[i] = 0.0;
            corrY[i] = 0.0;
            corrTh[i] = 0.0;
        }
        for (int it = 0; it < POSITION_ITERATIONS; it++) {
            detect();
            for (int k = 0; k < contacts; k++) {
                double c = cdepth[k] - SLOP_M;
                if (c <= 0.0) {
                    continue;
                }
                int a = ca[k];
                int b = cb[k];
                double nx = cnx[k];
                double ny = cny[k];
                double rax = a < 0 ? 0.0 : cpx[k] - x[a];
                double ray = a < 0 ? 0.0 : cpy[k] - y[a];
                double rbx = cpx[k] - x[b];
                double rby = cpy[k] - y[b];
                double ran = rax * ny - ray * nx;
                double rbn = rbx * ny - rby * nx;
                double kn = invMass(a) + invMass(b) + invInertia(a) * ran * ran + invInertia(b) * rbn * rbn;
                if (kn <= 0.0) {
                    continue;
                }
                double p = Math.min(POSITION_FACTOR * c, MAX_CORRECTION_M) / kn;
                move(b, p * invM[b] * nx, p * invM[b] * ny, p * invI[b] * rbn);
                if (a >= 0) {
                    move(a, -p * invM[a] * nx, -p * invM[a] * ny, -p * invI[a] * ran);
                }
            }
        }
    }

    private void move(int i, double dx, double dy, double dth) {
        x[i] += dx;
        y[i] += dy;
        th[i] += dth;
        corrX[i] += dx;
        corrY[i] += dy;
        corrTh[i] += dth;
    }

    /** Deepest overlap among the contacts {@link #detect} finds now (m; 0 with none). */
    public double maxDepth() {
        detect();
        double d = 0.0;
        for (int k = 0; k < contacts; k++) {
            d = Math.max(d, cdepth[k]);
        }
        return d;
    }
}
