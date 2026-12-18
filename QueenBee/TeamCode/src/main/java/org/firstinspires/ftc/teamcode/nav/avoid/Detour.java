package org.firstinspires.ftc.teamcode.nav.avoid;

/**
 * The cheap route around the HIVE frame (AUTONOMY.md 7: "every finishing move gets keep-outs too"): a visibility route
 * from a start point to a goal point around the frame grown by our half diagonal plus a margin
 * ({@link StaticKeepOuts#hiveGrowM}), through at most two of the grown frame's corners. It is the cached leg shape of
 * the live paths, the shape {@code drive/DriveToPose} follows on the assists and the forced park (the straight drives
 * that crossed a HIVE leg, G417), and the length behind {@code nav/LegGraph}'s leg times.
 * <ul>
 *   <li>A start inside the grown frame first leaves it straight out through the nearest face (unless the straight
 *   line to the goal keeps the footprint's half diagonal off the frame: {@code DriveToPose} turns while it drives, so a
 *   corner sweeps the half diagonal, and a half-side check let a turning corner clip a leg);</li>
 *   <li>a goal inside the grown frame is reached straight in from the nearest face, after the route to that face;</li>
 *   <li>otherwise the shortest of: straight, via one corner, or via two or three corners around one side, preferring
 *   the routes that keep off the robot circles given ({@link #useCircles}).</li>
 * </ul>
 * One box, at most 4 corners and {@link #MAX_CIRCLES} circles: bounded work (21 routes of at most 4 legs). Field
 * frame F, meters. Pure, allocation-free after
 * construction; one instance per user.
 */
public final class Detour {
    /** Waypoints held at most: exit, three corners, the face point before the goal, the goal. */
    public static final int MAX_POINTS = 6;
    /** Robot circles a plan can route around ({@link #useCircles}). */
    public static final int MAX_CIRCLES = 4;
    /** Corners and face points sit this far outside the grown frame (m). */
    public static final double CORNER_PAD_M = 0.08;

    private final double[] px = new double[MAX_POINTS];
    private final double[] py = new double[MAX_POINTS];
    private int count;
    private double length;
    private int corners;
    private int circleCount;
    private boolean circlesClear = true;

    /** Robot circles the next plans route around (F, m: center and keep-out radius, our size included). */
    public final double[] circleX = new double[MAX_CIRCLES];
    public final double[] circleY = new double[MAX_CIRCLES];
    public final double[] circleR = new double[MAX_CIRCLES];

    /**
     * Use the first {@code n} of {@link #circleX}, {@link #circleY}, {@link #circleR} in the next plans (0: none, at
     * most {@link #MAX_CIRCLES}): a route whose leg crosses one is taken only when no other route clears them all. A
     * circle that holds the start or the goal counts only out to just inside that point.
     */
    public void useCircles(int n) {
        circleCount = Math.max(0, Math.min(n, MAX_CIRCLES));
    }

    /** The last plan's route keeps off every circle given ({@link #useCircles}); true with none. */
    public boolean circlesClear() {
        return circlesClear;
    }

    /**
     * Plans the route from (x, y) to (gx, gy) around the HIVE frame grown by {@code grow}; returns the waypoint count
     * (at least 1: the last waypoint is always the goal). Non-finite input gives the goal alone.
     */
    public int plan(double x, double y, double gx, double gy, double grow) {
        count = 0;
        length = 0.0;
        corners = 0;
        circlesClear = true;
        if (!finite(x) || !finite(y) || !finite(gx) || !finite(gy) || !finite(grow)) {
            add(gx, gy, x, y);
            return count;
        }
        double sx = x;
        double sy = y;
        double hard = StaticKeepOuts.HALF_DIAGONAL_M;
        boolean startIn = StaticKeepOuts.insideHive(sx, sy, grow);
        boolean goalIn = StaticKeepOuts.insideHive(gx, gy, grow);
        if (startIn) {
            if (!StaticKeepOuts.segmentHitsHive(sx, sy, gx, gy, hard)) {
                add(gx, gy, sx, sy);
                return count;
            }
            double ex = exitX(sx, sy, grow);
            double ey = exitY(sx, sy, grow);
            if (StaticKeepOuts.insideHive(sx, sy, 0.0)) {
                // under the frame: leave through the middle of the open side, clear of the corner legs
                boolean viaY = ey != sy;
                ex = clampExit(ex, StaticKeepOuts.HIVE_CX_M, StaticKeepOuts.LEG_DX_M, viaY);
                ey = clampExit(ey, StaticKeepOuts.HIVE_CY_M, StaticKeepOuts.LEG_DY_M, !viaY);
            }
            add(ex, ey, sx, sy);
            sx = ex;
            sy = ey;
        }
        double tx = gx;
        double ty = gy;
        if (goalIn) {
            tx = exitX(gx, gy, grow);
            ty = exitY(gx, gy, grow);
        }
        around(sx, sy, tx, ty, grow);
        if (goalIn) {
            add(gx, gy, tx, ty);
        }
        return count;
    }

    /**
     * The route from an outside point to an outside point: the shortest of straight, one corner, two or three corners
     * around one side, first among the routes that clear the circles too, else among those that clear the frame.
     */
    private void around(double sx, double sy, double tx, double ty, double grow) {
        double hx = StaticKeepOuts.HIVE_HALF_X_M + grow + CORNER_PAD_M;
        double hy = StaticKeepOuts.HIVE_HALF_Y_M + grow + CORNER_PAD_M;
        double best = Double.POSITIVE_INFINITY;
        int bestA = -2;
        int bestDir = 0;
        int bestN = 0;
        boolean bestClear = false;
        // n corners from corner a stepping dir around the ring (n 0: straight)
        for (int n = 0; n <= 3; n++) {
            for (int a = 0; a < (n == 0 ? 1 : 4); a++) {
                for (int dir = -1; dir <= (n <= 1 ? -1 : 1); dir += 2) {
                    double len = 0.0;
                    boolean ok = true;
                    boolean clear = true;
                    double lx = sx;
                    double ly = sy;
                    for (int k = 0; k <= n && ok; k++) {
                        double px;
                        double py;
                        if (k < n) {
                            int c = ((a + dir * k) % 4 + 4) % 4;
                            px = cornerX(c, hx);
                            py = cornerY(c, hy);
                        } else {
                            px = tx;
                            py = ty;
                        }
                        if (StaticKeepOuts.segmentHitsHive(lx, ly, px, py, grow)) {
                            ok = false;
                        } else if (clear && hitsCircle(lx, ly, px, py, sx, sy, tx, ty)) {
                            clear = false;
                        }
                        len += StrictMath.hypot(px - lx, py - ly);
                        lx = px;
                        ly = py;
                    }
                    if (!ok) {
                        continue;
                    }
                    boolean better = clear && !bestClear || clear == bestClear && len < best;
                    if (better) {
                        best = len;
                        bestA = a;
                        bestDir = dir;
                        bestN = n;
                        bestClear = clear;
                    }
                }
            }
        }
        circlesClear = bestClear || circleCount == 0;
        double lx = sx;
        double ly = sy;
        for (int k = 0; k < bestN && bestA >= 0; k++) {
            int c = ((bestA + bestDir * k) % 4 + 4) % 4;
            add(cornerX(c, hx), cornerY(c, hy), lx, ly);
            corners++;
            lx = px[count - 1];
            ly = py[count - 1];
        }
        add(tx, ty, lx, ly);
    }

    /**
     * The segment (x0, y0)-(x1, y1) passes within a circle's radius; a circle holding the route's start (sx, sy) or
     * end (tx, ty) counts only out to just inside that point.
     */
    private boolean hitsCircle(double x0, double y0, double x1, double y1, double sx, double sy, double tx, double ty) {
        for (int i = 0; i < circleCount; i++) {
            double r = circleR[i];
            r = Math.min(r, StrictMath.hypot(sx - circleX[i], sy - circleY[i]) - 1e-3);
            r = Math.min(r, StrictMath.hypot(tx - circleX[i], ty - circleY[i]) - 1e-3);
            if (r > 0.0 && segmentDistance(x0, y0, x1, y1, circleX[i], circleY[i]) < r) {
                return true;
            }
        }
        return false;
    }

    /** Distance from (px, py) to the segment (x0, y0)-(x1, y1). */
    static double segmentDistance(double x0, double y0, double x1, double y1, double px, double py) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double l2 = dx * dx + dy * dy;
        double t = l2 > 1e-12 ? ((px - x0) * dx + (py - y0) * dy) / l2 : 0.0;
        t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
        return StrictMath.hypot(x0 + t * dx - px, y0 + t * dy - py);
    }

    /** Corner {@code i} of the padded frame, in ring order: (-,-), (+,-), (+,+), (-,+). */
    private static double cornerX(int i, double hx) {
        return StaticKeepOuts.HIVE_CX_M + (i == 1 || i == 2 ? hx : -hx);
    }

    private static double cornerY(int i, double hy) {
        return StaticKeepOuts.HIVE_CY_M + (i >= 2 ? hy : -hy);
    }

    /**
     * For a coordinate along the exit face ({@code along}): kept within the legs' offset {@code legD} less our half
     * diagonal, the leg half, and the pad, so the exit line passes between the two legs of that side.
     */
    private static double clampExit(double v, double c, double legD, boolean along) {
        if (!along) {
            return v;
        }
        double room = Math.max(0.0, legD - StaticKeepOuts.HALF_DIAGONAL_M - StaticKeepOuts.LEG_HALF_M - CORNER_PAD_M);
        return Math.max(c - room, Math.min(c + room, v));
    }

    /** The point just outside the grown frame's nearest face from (x, y), straight out along that face's normal. */
    private static double exitX(double x, double y, double grow) {
        double dx = StaticKeepOuts.HIVE_HALF_X_M + grow - Math.abs(x - StaticKeepOuts.HIVE_CX_M);
        double dy = StaticKeepOuts.HIVE_HALF_Y_M + grow - Math.abs(y - StaticKeepOuts.HIVE_CY_M);
        if (dx <= dy) {
            double s = x >= StaticKeepOuts.HIVE_CX_M ? 1.0 : -1.0;
            return StaticKeepOuts.HIVE_CX_M + s * (StaticKeepOuts.HIVE_HALF_X_M + grow + CORNER_PAD_M);
        }
        return x;
    }

    private static double exitY(double x, double y, double grow) {
        double dx = StaticKeepOuts.HIVE_HALF_X_M + grow - Math.abs(x - StaticKeepOuts.HIVE_CX_M);
        double dy = StaticKeepOuts.HIVE_HALF_Y_M + grow - Math.abs(y - StaticKeepOuts.HIVE_CY_M);
        if (dx > dy) {
            double s = y >= StaticKeepOuts.HIVE_CY_M ? 1.0 : -1.0;
            return StaticKeepOuts.HIVE_CY_M + s * (StaticKeepOuts.HIVE_HALF_Y_M + grow + CORNER_PAD_M);
        }
        return y;
    }

    private void add(double x, double y, double fromX, double fromY) {
        if (count >= MAX_POINTS) {
            return;
        }
        px[count] = x;
        py[count] = y;
        count++;
        if (finite(fromX) && finite(fromY) && finite(x) && finite(y)) {
            length += StrictMath.hypot(x - fromX, y - fromY);
        }
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** Waypoints of the last plan (the last is the goal). */
    public int count() {
        return count;
    }

    public double x(int i) {
        return px[i];
    }

    public double y(int i) {
        return py[i];
    }

    /** The first waypoint: where to drive now. */
    public double nextX() {
        return px[0];
    }

    public double nextY() {
        return py[0];
    }

    /** Total route length of the last plan (m). */
    public double length() {
        return length;
    }

    /** HIVE corners the last route turns at (0 to 3). */
    public int corners() {
        return corners;
    }

    /** The last plan goes straight to the goal. */
    public boolean direct() {
        return count == 1;
    }
}
