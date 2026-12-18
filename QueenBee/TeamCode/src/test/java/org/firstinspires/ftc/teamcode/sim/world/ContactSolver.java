package org.firstinspires.ftc.teamcode.sim.world;

/**
 * The sim's hand-written 2D rigid-body contact solver (AUTONOMY.md 11.1, decision AU-3: no new library): oriented boxes
 * (robots, HIVE legs and foot bars) and circles (FLOWER pipes), the four perimeter walls as half-planes, sequential
 * impulses with Coulomb friction and restitution, then a non-energetic position projection that removes the overlap.
 * Static bodies have zero inverse mass. Preallocated: a solve allocates nothing; no randomness, no wall clock.
 *
 * <p>Use per physics step: {@link #clear} (or keep the static bodies with {@link #keep}), add the bodies, then
 * {@link #detect}, {@link #solveVelocities}, and {@link #solvePositions}. The contacts the velocity phase saw stay in the
 * report arrays ({@code report*}) for the referee and the event log; the position phase re-detects on its own.
 *
 * <p>Conventions: frame F (m, rad), normals point from body A to body B; a wall is body {@link #WALL_X0} to
 * {@link #WALL_YS} (negative ids, always A, static). Velocities are field-frame m/s and rad/s.
 */
public final class ContactSolver {
    public static final int BOX = 0;
    public static final int CIRCLE = 1;
    public static final int MAX_BODIES = 24;
    public static final int MAX_CONTACTS = 128;
    /** Wall ids (the A side of a wall contact): x = 0 (red alliance wall), x = size, y = 0 (audience), y = size. */
    public static final int WALL_X0 = -1;
    public static final int WALL_XS = -2;
    public static final int WALL_Y0 = -3;
    public static final int WALL_YS = -4;

    // ---- material and solver settings [est until FieldLab]
    /** Robot-robot and robot-element restitution. */
    public double restitution = 0.1;
    /** Body-body friction coefficient. */
    public double friction = 0.4;
    /** Body-wall friction coefficient. */
    public double wallFriction = 0.3;
    /** Approach speeds under this bounce with no restitution (m/s): resting contact never jitters. */
    public double restitutionThresholdMps = 0.25;
    public int velocityIterations = 8;
    public int positionIterations = 3;
    /** Overlap left alone (m). */
    public double slopM = 0.0005;
    /** Share of the overlap one position iteration removes. */
    public double positionFactor = 0.8;
    /** Most correction per contact per iteration (m). */
    public double maxCorrectionM = 0.02;
    /** The field's side (m); walls at 0 and here. */
    public double fieldSizeM;
    public boolean walls = true;

    // ---- bodies
    public int n;
    public final int[] shape = new int[MAX_BODIES];
    public final double[] x = new double[MAX_BODIES];
    public final double[] y = new double[MAX_BODIES];
    public final double[] th = new double[MAX_BODIES];
    public final double[] vx = new double[MAX_BODIES];
    public final double[] vy = new double[MAX_BODIES];
    public final double[] w = new double[MAX_BODIES];
    public final double[] invM = new double[MAX_BODIES];
    public final double[] invI = new double[MAX_BODIES];
    public final double[] hx = new double[MAX_BODIES];
    public final double[] hy = new double[MAX_BODIES];
    public final double[] r = new double[MAX_BODIES];
    /** The position correction the last {@link #solvePositions} applied to each body (m, m, rad). */
    public final double[] corrX = new double[MAX_BODIES];
    public final double[] corrY = new double[MAX_BODIES];
    public final double[] corrTh = new double[MAX_BODIES];
    /** Cached cos and sin of each body's heading (refreshed by {@link #detect}). */
    private final double[] cs = new double[MAX_BODIES];
    private final double[] sn = new double[MAX_BODIES];

    // ---- working contacts
    public int contacts;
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
    /** Contacts dropped because the table was full (a test watches it stays 0). */
    public long overflow;

    // ---- the velocity phase's contacts, kept for the event log
    public int reportCount;
    public final int[] reportA = new int[MAX_CONTACTS];
    public final int[] reportB = new int[MAX_CONTACTS];
    public final double[] reportNx = new double[MAX_CONTACTS];
    public final double[] reportNy = new double[MAX_CONTACTS];
    public final double[] reportDepth = new double[MAX_CONTACTS];
    /** Approach speed along the normal before the solve (m/s, 0 when separating). */
    public final double[] reportImpactMps = new double[MAX_CONTACTS];
    /** Normal impulse the solve applied (N s). */
    public final double[] reportImpulse = new double[MAX_CONTACTS];

    // scratch for contact points
    private final double[] px4 = new double[8];
    private final double[] py4 = new double[8];
    private final double[] d4 = new double[8];

    public ContactSolver(double fieldSizeM) {
        this.fieldSizeM = fieldSizeM;
    }

    /** Removes every body. */
    public void clear() {
        n = 0;
    }

    /** Keeps the first {@code count} bodies (the static ones) and removes the rest. */
    public void keep(int count) {
        n = count;
    }

    /** Adds an oriented box; {@code massKg <= 0} makes it static. Returns its index. */
    public int addBox(double cx, double cy, double heading, double halfX, double halfY, double massKg,
                      double inertiaKgM2) {
        int i = n++;
        shape[i] = BOX;
        set(i, cx, cy, heading);
        hx[i] = halfX;
        hy[i] = halfY;
        r[i] = Math.sqrt(halfX * halfX + halfY * halfY);
        invM[i] = massKg > 0.0 ? 1.0 / massKg : 0.0;
        invI[i] = massKg > 0.0 && inertiaKgM2 > 0.0 ? 1.0 / inertiaKgM2 : 0.0;
        return i;
    }

    /** Adds a circle (no rotation inertia); {@code massKg <= 0} makes it static. Returns its index. */
    public int addCircle(double cx, double cy, double radius, double massKg) {
        int i = n++;
        shape[i] = CIRCLE;
        set(i, cx, cy, 0.0);
        hx[i] = radius;
        hy[i] = radius;
        r[i] = radius;
        invM[i] = massKg > 0.0 ? 1.0 / massKg : 0.0;
        invI[i] = 0.0;
        return i;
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

    /** Sets body {@code i}'s pose and velocity. */
    public void state(int i, double cx, double cy, double heading, double vxMps, double vyMps, double omega) {
        x[i] = cx;
        y[i] = cy;
        th[i] = heading;
        vx[i] = vxMps;
        vy[i] = vyMps;
        w[i] = omega;
    }

    /** Total kinetic energy of the dynamic bodies for given masses and inertias (J). */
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

    // ------------------------------------------------------------------------------------------------ detection

    /** Finds every contact among the bodies and with the walls (fills the working table). */
    public void detect() {
        contacts = 0;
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
                if (shape[i] == BOX && shape[j] == BOX) {
                    boxBox(i, j);
                } else if (shape[i] == BOX) {
                    boxCircle(i, j, false);
                } else if (shape[j] == BOX) {
                    boxCircle(j, i, true);
                } else {
                    circleCircle(i, j);
                }
            }
        }
        if (walls) {
            for (int i = 0; i < n; i++) {
                if (invM[i] > 0.0) {
                    wallContacts(i);
                }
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

    private void circleCircle(int a, int b) {
        double dx = x[b] - x[a];
        double dy = y[b] - y[a];
        double d2 = dx * dx + dy * dy;
        double rr = r[a] + r[b];
        if (d2 >= rr * rr) {
            return;
        }
        double dist = Math.sqrt(d2);
        double nx = dist > 1e-12 ? dx / dist : 1.0;
        double ny = dist > 1e-12 ? dy / dist : 0.0;
        add(a, b, nx, ny, x[a] + nx * r[a], y[a] + ny * r[a], rr - dist, friction);
    }

    private void wallContacts(int i) {
        double size = fieldSizeM;
        if (shape[i] == CIRCLE) {
            wallPoint(i, x[i] - r[i], y[i], x[i] + r[i], y[i], x[i], y[i] - r[i], x[i], y[i] + r[i]);
            return;
        }
        for (int c = 0; c < 4; c++) {
            double lx = (c & 1) == 0 ? -hx[i] : hx[i];
            double ly = (c & 2) == 0 ? -hy[i] : hy[i];
            double px = x[i] + cs[i] * lx - sn[i] * ly;
            double py = y[i] + sn[i] * lx + cs[i] * ly;
            if (px < 0.0) {
                add(WALL_X0, i, 1.0, 0.0, px, py, -px, wallFriction);
            } else if (px > size) {
                add(WALL_XS, i, -1.0, 0.0, px, py, px - size, wallFriction);
            }
            if (py < 0.0) {
                add(WALL_Y0, i, 0.0, 1.0, px, py, -py, wallFriction);
            } else if (py > size) {
                add(WALL_YS, i, 0.0, -1.0, px, py, py - size, wallFriction);
            }
        }
    }

    private void wallPoint(int i, double lxp, double lyp, double rxp, double ryp, double bxp, double byp, double txp,
                           double typ) {
        double size = fieldSizeM;
        if (lxp < 0.0) {
            add(WALL_X0, i, 1.0, 0.0, lxp, lyp, -lxp, wallFriction);
        }
        if (rxp > size) {
            add(WALL_XS, i, -1.0, 0.0, rxp, ryp, rxp - size, wallFriction);
        }
        if (byp < 0.0) {
            add(WALL_Y0, i, 0.0, 1.0, bxp, byp, -byp, wallFriction);
        }
        if (typ > size) {
            add(WALL_YS, i, 0.0, -1.0, txp, typ, typ - size, wallFriction);
        }
    }

    // ------------------------------------------------------------------------------------------------ velocity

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
            double rat = rax * nx + ray * ny;   // r x t with t = (-ny, nx)
            double rbt = rbx * nx + rby * ny;
            double ma = invMass(a);
            double mb = invMass(b);
            double ia = invInertia(a);
            double ib = invInertia(b);
            ckn[k] = ma + mb + ia * ran * ran + ib * rbn * rbn;
            ckt[k] = ma + mb + ia * rat * rat + ib * rbt * rbt;
            double vn = relNormal(k);
            cbias[k] = vn < -restitutionThresholdMps ? -restitution * vn : 0.0;
            cjn[k] = 0.0;
            cjt[k] = 0.0;
            reportImpactMps[k] = vn < 0.0 ? -vn : 0.0;
        }
        for (int it = 0; it < velocityIterations; it++) {
            for (int k = 0; k < contacts; k++) {
                if (ckn[k] <= 0.0) {
                    continue;
                }
                double nx = cnx[k];
                double ny = cny[k];
                double vn = relNormal(k);
                double dj = (cbias[k] - vn) / ckn[k];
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
        reportCount = contacts;
        for (int k = 0; k < contacts; k++) {
            reportA[k] = ca[k];
            reportB[k] = cb[k];
            reportNx[k] = cnx[k];
            reportNy[k] = cny[k];
            reportDepth[k] = cdepth[k];
            reportImpulse[k] = cjn[k];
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

    // ------------------------------------------------------------------------------------------------ position

    /** Removes the overlap by projection (re-detects each iteration); records each body's correction. */
    public void solvePositions() {
        for (int i = 0; i < n; i++) {
            corrX[i] = 0.0;
            corrY[i] = 0.0;
            corrTh[i] = 0.0;
        }
        for (int it = 0; it < positionIterations; it++) {
            detect();
            for (int k = 0; k < contacts; k++) {
                double c = cdepth[k] - slopM;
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
                double p = Math.min(positionFactor * c, maxCorrectionM) / kn;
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
