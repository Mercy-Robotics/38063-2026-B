package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Things on the field that block a wall-sensor ray or a camera line of sight (TEST-PLAN.md 6.3 wall-ray and Limelight
 * rows, M3-PLAN.md 6): balls (spheres), robots (oriented boxes, a partner or a defender), the HIVE's legs (upright
 * boxes), and the FLOWERs (a base plate box and an upright pipe). Fixed capacity, filled at setup; a ray query
 * allocates nothing.
 *
 * <p>Field elements use {@code FieldConfig} values and game-manual values only, never field-CAD numbers. What the
 * manual does not give is a stated placeholder [est] until FieldLab measures it (FL-04):
 * <ul>
 * <li>HIVE: the frame is {@code HIVE_FRAME_WIDTH_M} wide along x and {@code HIVE_FRAME_DEPTH_M} deep along y
 * (Competition Manual TU13 9.6), centered on the field; a leg at each frame corner, {@code HIVE_LEG_SIZE_M} square
 * ([MEASURE] placeholder), from the floor to the pivot height.</li>
 * <li>FLOWER: a base plate {@code FLOWER_BRACKET_ALONG_WALL_M} along the wall by {@code 2 x FLOWER_AXIS_FROM_WALL_M} out,
 * up to {@code FLOWER_BASE_PLATE_TOP_M}; a pipe on the axis, half the top opening in radius [est], up to the top
 * ring.</li>
 * <li>Robots: an 18 in square box (Competition Manual TU13 R102 starting size), 18 in tall.</li>
 * <li>Balls: spheres of the manual diameters ({@code PIECE_POLLEN_DIAMETER_M}, {@code PIECE_NECTAR_DIAMETER_M}) resting
 * on the tiles.</li>
 * </ul>
 *
 * <p>AUTONOMY.md 11.1 (lane D): the sim arena's agents register here as moving robot boxes ({@link #of},
 * {@link #addRobot}, {@link #moveBox}), so a driving partner or opponent blocks the wall cones and the camera; and the
 * arena's contact solver takes its static HIVE geometry from {@link #hiveContactBoxes} and {@link #flowerPipes}, the same
 * game-manual numbers as the ray blockers. The HIVE base adds a foot bar between the audience and rear legs on each side
 * (TU13 9.6 shows the bars; their width here is the leg size [MEASURE placeholder, FL-04]).
 */
public final class FieldBlockers {
    /** What a blocker is (the truth label a ray reports). */
    public enum Kind { NONE, BALL, ROBOT, HIVE, FLOWER }

    static final int MAX_BOXES = 32;
    static final int MAX_SPHERES = 64;
    static final int MAX_CYLINDERS = 8;

    /** HIVE frame depth along y (Competition Manual TU13 9.6). */
    static final double HIVE_FRAME_DEPTH_M = FieldConfig.HIVE_FRAME_DEPTH_M;
    /** HIVE frame half width along x (Competition Manual TU13 9.6). */
    static final double HIVE_FRAME_HALF_X_M = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0;
    /** HIVE leg size (square) [MEASURE placeholder, FL-04]. */
    static final double HIVE_LEG_M = FieldConfig.HIVE_LEG_SIZE_M;
    /** Robot box side and height: the 18 in starting size (Competition Manual TU13 R102). */
    static final double ROBOT_SIDE_M = 18.0 * 0.0254;

    // Oriented boxes: center, half sizes, heading, height band.
    private final double[] bx = new double[MAX_BOXES];
    private final double[] by = new double[MAX_BOXES];
    private final double[] bhx = new double[MAX_BOXES];
    private final double[] bhy = new double[MAX_BOXES];
    private final double[] bcos = new double[MAX_BOXES];
    private final double[] bsin = new double[MAX_BOXES];
    private final double[] bz0 = new double[MAX_BOXES];
    private final double[] bz1 = new double[MAX_BOXES];
    private final Kind[] bkind = new Kind[MAX_BOXES];
    private final boolean[] bon = new boolean[MAX_BOXES];
    private int boxes;

    private final double[] sx = new double[MAX_SPHERES];
    private final double[] sy = new double[MAX_SPHERES];
    private final double[] sz = new double[MAX_SPHERES];
    private final double[] sr = new double[MAX_SPHERES];
    private final boolean[] son = new boolean[MAX_SPHERES];
    private int spheres;

    private final double[] cx = new double[MAX_CYLINDERS];
    private final double[] cy = new double[MAX_CYLINDERS];
    private final double[] cr = new double[MAX_CYLINDERS];
    private final double[] cz0 = new double[MAX_CYLINDERS];
    private final double[] cz1 = new double[MAX_CYLINDERS];
    private final Kind[] ckind = new Kind[MAX_CYLINDERS];
    private final boolean[] con = new boolean[MAX_CYLINDERS];
    private int cylinders;

    /** The kind of the nearest blocker the last {@link #hit} found ({@link Kind#NONE} for none). */
    public Kind lastKind = Kind.NONE;

    /** The world's blockers, created and wired to the wall rays on first use (the arena registers its agents here). */
    public static FieldBlockers of(SimWorld world) {
        return world.blockers();
    }

    /** Boxes in use. */
    public int boxCount() {
        return boxes;
    }

    /** The kind of box {@code i}. */
    public Kind boxKind(int i) {
        return bkind[i];
    }

    /** True when box {@code i} blocks rays now. */
    public boolean boxIsOn(int i) {
        return bon[i];
    }

    /** Box {@code i}'s center (x, y, m) into {@code out[0..1]}. */
    public void boxCenter(int i, double[] out) {
        out[0] = bx[i];
        out[1] = by[i];
    }

    /**
     * Turns off every robot box registered so far (a scenario's static partner box, {@code SimWorld.partnerRobot}):
     * the arena replaces it with a driving agent. Returns how many it turned off.
     */
    public int robotsOff() {
        int n = 0;
        for (int i = 0; i < boxes; i++) {
            if (bkind[i] == Kind.ROBOT && bon[i]) {
                bon[i] = false;
                n++;
            }
        }
        return n;
    }

    /**
     * The HIVE base as static contact boxes (center x, y, half x, half y; 4 doubles each) into {@code out}: the four legs
     * and the two foot bars (along y, between the audience and the rear leg on each side). Returns the box count (6).
     */
    public static int hiveContactBoxes(double[] out) {
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double hx = HIVE_FRAME_HALF_X_M - HIVE_LEG_M / 2.0;
        double hy = HIVE_FRAME_DEPTH_M / 2.0 - HIVE_LEG_M / 2.0;
        double leg = HIVE_LEG_M / 2.0;
        int n = 0;
        for (int sxSign = -1; sxSign <= 1; sxSign += 2) {
            for (int sySign = -1; sySign <= 1; sySign += 2) {
                n = putBox(out, n, mid + sxSign * hx, mid + sySign * hy, leg, leg);
            }
        }
        for (int sxSign = -1; sxSign <= 1; sxSign += 2) {
            n = putBox(out, n, mid + sxSign * hx, mid, leg, hy - leg);
        }
        return n;
    }

    /** The four FLOWER pipes as static contact circles (x, y, r; 3 doubles each) into {@code out}; returns 4. */
    public static int flowerPipes(double[] out) {
        double r = FieldConfig.FLOWER_TOP_OPENING_M / 2.0;
        double[] xy = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M,
                FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
                FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M,
                FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
        for (int i = 0; i < 4; i++) {
            out[3 * i] = xy[2 * i];
            out[3 * i + 1] = xy[2 * i + 1];
            out[3 * i + 2] = r;
        }
        return 4;
    }

    private static int putBox(double[] out, int n, double x, double y, double hx, double hy) {
        out[4 * n] = x;
        out[4 * n + 1] = y;
        out[4 * n + 2] = hx;
        out[4 * n + 3] = hy;
        return n + 1;
    }

    /** Adds an upright oriented box; returns its id. */
    int addBox(double x, double y, double halfX, double halfY, double headingRad, double zLo, double zHi, Kind kind) {
        int i = boxes++;
        bhx[i] = halfX;
        bhy[i] = halfY;
        bz0[i] = zLo;
        bz1[i] = zHi;
        bkind[i] = kind;
        bon[i] = true;
        moveBox(i, x, y, headingRad);
        return i;
    }

    /** Moves box {@code i} (a partner robot driving). */
    public void moveBox(int i, double x, double y, double headingRad) {
        bx[i] = x;
        by[i] = y;
        bcos[i] = StrictMath.cos(headingRad);
        bsin[i] = StrictMath.sin(headingRad);
    }

    /** Turns box {@code i} on or off. */
    public void boxOn(int i, boolean on) {
        bon[i] = on;
    }

    /** Adds a ball of diameter {@code d} resting on the tiles at (x, y); returns its id. */
    int addBall(double x, double y, double d) {
        int i = spheres++;
        sx[i] = x;
        sy[i] = y;
        sz[i] = d / 2.0;
        sr[i] = d / 2.0;
        son[i] = true;
        return i;
    }

    /** Moves or removes ball {@code i}. */
    void moveBall(int i, double x, double y, boolean on) {
        sx[i] = x;
        sy[i] = y;
        son[i] = on;
    }

    /** Adds an upright cylinder; returns its id. */
    int addCylinder(double x, double y, double r, double zLo, double zHi, Kind kind) {
        int i = cylinders++;
        cx[i] = x;
        cy[i] = y;
        cr[i] = r;
        cz0[i] = zLo;
        cz1[i] = zHi;
        ckind[i] = kind;
        con[i] = true;
        return i;
    }

    /** A partner robot box (18 in, R102) centered at (x, y) facing {@code headingRad}; returns its box id. */
    public int addRobot(double x, double y, double headingRad) {
        double h = ROBOT_SIDE_M / 2.0;
        return addBox(x, y, h, h, headingRad, 0.0, ROBOT_SIDE_M, Kind.ROBOT);
    }

    /** A robot box of half side {@code halfSideM} (an arena agent; at most the 18 in start size); returns its box id. */
    public int addRobot(double x, double y, double headingRad, double halfSideM) {
        return addBox(x, y, halfSideM, halfSideM, headingRad, 0.0, ROBOT_SIDE_M, Kind.ROBOT);
    }

    /** The fixed field elements: the two HIVEs' legs and the four FLOWERs. */
    FieldBlockers addFieldElements() {
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double hx = HIVE_FRAME_HALF_X_M - HIVE_LEG_M / 2.0;
        double hy = HIVE_FRAME_DEPTH_M / 2.0 - HIVE_LEG_M / 2.0;
        double leg = HIVE_LEG_M / 2.0;
        for (int sxSign = -1; sxSign <= 1; sxSign += 2) {
            for (int sySign = -1; sySign <= 1; sySign += 2) {
                addBox(mid + sxSign * hx, mid + sySign * hy, leg, leg, 0.0, 0.0, FieldConfig.HIVE_PIVOT_Z_M,
                        Kind.HIVE);
            }
        }
        flower(FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, true);
        flower(FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M, false);
        flower(FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, true);
        flower(FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M, false);
        return this;
    }

    /** One FLOWER: the base plate against its wall and the pipe on its axis [est]. */
    private void flower(double ax, double ay, boolean onSideWall) {
        double along = FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / 2.0;
        double out = FieldConfig.FLOWER_AXIS_FROM_WALL_M;
        // The plate spans from the wall face to twice the axis distance; its center is on the axis.
        double halfX = onSideWall ? out : along;
        double halfY = onSideWall ? along : out;
        addBox(ax, ay, halfX, halfY, 0.0, 0.0, FieldConfig.FLOWER_BASE_PLATE_TOP_M, Kind.FLOWER);
        addCylinder(ax, ay, FieldConfig.FLOWER_TOP_OPENING_M / 2.0, 0.0, FieldConfig.FLOWER_TOP_RING_TOP_M,
                Kind.FLOWER);
    }

    /**
     * The nearest blocker along the ray from (ox, oy, oz) in the unit direction (dx, dy, dz), up to {@code maxT}
     * meters; returns the distance or {@code +inf}, and sets {@link #lastKind}.
     */
    public double hit(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) {
        double best = maxT;
        Kind kind = Kind.NONE;
        for (int i = 0; i < boxes; i++) {
            if (!bon[i]) {
                continue;
            }
            double t = boxHit(i, ox, oy, oz, dx, dy, dz);
            if (t < best) {
                best = t;
                kind = bkind[i];
            }
        }
        for (int i = 0; i < spheres; i++) {
            if (!son[i]) {
                continue;
            }
            double t = sphereHit(i, ox, oy, oz, dx, dy, dz);
            if (t < best) {
                best = t;
                kind = Kind.BALL;
            }
        }
        for (int i = 0; i < cylinders; i++) {
            if (!con[i]) {
                continue;
            }
            double t = cylinderHit(i, ox, oy, oz, dx, dy, dz);
            if (t < best) {
                best = t;
                kind = ckind[i];
            }
        }
        lastKind = kind;
        return kind == Kind.NONE ? Double.POSITIVE_INFINITY : best;
    }

    /** True when the segment from (ox, oy, oz) to (px, py, pz) is blocked before it reaches the point. */
    public boolean blocks(double ox, double oy, double oz, double px, double py, double pz) {
        double dx = px - ox;
        double dy = py - oy;
        double dz = pz - oz;
        double len = StrictMath.sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-9) {
            return false;
        }
        // Stop 1 cm short so the target's own surface never blocks it.
        return hit(ox, oy, oz, dx / len, dy / len, dz / len, len - 0.01) < len - 0.01;
    }

    /** Slab test in the box's own frame. */
    private double boxHit(int i, double ox, double oy, double oz, double dx, double dy, double dz) {
        double rx = ox - bx[i];
        double ry = oy - by[i];
        double lox = bcos[i] * rx + bsin[i] * ry;
        double loy = -bsin[i] * rx + bcos[i] * ry;
        double ldx = bcos[i] * dx + bsin[i] * dy;
        double ldy = -bsin[i] * dx + bcos[i] * dy;
        double t0 = 0.0;
        double t1 = Double.POSITIVE_INFINITY;
        // x slab
        if (Math.abs(ldx) < 1e-12) {
            if (lox < -bhx[i] || lox > bhx[i]) {
                return Double.POSITIVE_INFINITY;
            }
        } else {
            double a = (-bhx[i] - lox) / ldx;
            double b = (bhx[i] - lox) / ldx;
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        if (Math.abs(ldy) < 1e-12) {
            if (loy < -bhy[i] || loy > bhy[i]) {
                return Double.POSITIVE_INFINITY;
            }
        } else {
            double a = (-bhy[i] - loy) / ldy;
            double b = (bhy[i] - loy) / ldy;
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        if (Math.abs(dz) < 1e-12) {
            if (oz < bz0[i] || oz > bz1[i]) {
                return Double.POSITIVE_INFINITY;
            }
        } else {
            double a = (bz0[i] - oz) / dz;
            double b = (bz1[i] - oz) / dz;
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        return t0 <= t1 ? t0 : Double.POSITIVE_INFINITY;
    }

    private double sphereHit(int i, double ox, double oy, double oz, double dx, double dy, double dz) {
        double rx = ox - sx[i];
        double ry = oy - sy[i];
        double rz = oz - sz[i];
        double b = rx * dx + ry * dy + rz * dz;
        double c = rx * rx + ry * ry + rz * rz - sr[i] * sr[i];
        double disc = b * b - c;
        if (disc < 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        double q = StrictMath.sqrt(disc);
        double t = -b - q;
        if (t < 0.0) {
            t = -b + q;
        }
        return t < 0.0 ? Double.POSITIVE_INFINITY : t;
    }

    private double cylinderHit(int i, double ox, double oy, double oz, double dx, double dy, double dz) {
        double rx = ox - cx[i];
        double ry = oy - cy[i];
        double a = dx * dx + dy * dy;
        if (a < 1e-12) {
            return Double.POSITIVE_INFINITY;
        }
        double b = rx * dx + ry * dy;
        double c = rx * rx + ry * ry - cr[i] * cr[i];
        double disc = b * b - a * c;
        if (disc < 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        double q = StrictMath.sqrt(disc);
        double t = (-b - q) / a;
        if (t < 0.0) {
            t = (-b + q) / a;
        }
        if (t < 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        double z = oz + t * dz;
        return z >= cz0[i] && z <= cz1[i] ? t : Double.POSITIVE_INFINITY;
    }
}
