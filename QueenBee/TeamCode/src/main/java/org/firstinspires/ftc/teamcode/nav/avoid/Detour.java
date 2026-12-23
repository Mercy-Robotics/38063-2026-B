package org.firstinspires.ftc.teamcode.nav.avoid;

/**
 * The shortest route around the HIVE frame grown by {@code grow}: straight, or through one to three of its padded
 * corners, preferring the routes that keep off the given robot circles. A start or goal inside the grown frame is left
 * or reached straight through the nearest face. Bounded work (21 routes of at most 4 legs), allocation-free; one
 * instance per user. Field frame F, meters.
 */
public final class Detour {
    /** Exit, three corners, the face point before the goal, the goal. */
    public static final int MAX_POINTS = 6;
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

    /** Robot circles: center and keep-out radius, our size included. */
    public final double[] circleX = new double[MAX_CIRCLES];
    public final double[] circleY = new double[MAX_CIRCLES];
    public final double[] circleR = new double[MAX_CIRCLES];

    /**
     * Uses the first {@code n} circles in the next plans. A circle that holds the start or the goal counts only out to
     * just inside that point.
     */
    public void useCircles(int n) {
        circleCount = Math.max(0, Math.min(n, MAX_CIRCLES));
    }

    /** The last plan's route keeps off every circle; when no route does, the shortest that clears the frame is used. */
    public boolean circlesClear() {
        return circlesClear;
    }

    /**
     * Returns the waypoint count (at least 1: the last waypoint is always the goal). Non-finite input gives the goal
     * alone.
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
        boolean goalIn = StaticKeepOuts.insideHive(gx, gy, grow);
        if (StaticKeepOuts.insideHive(sx, sy, grow)) {
            // DriveToPose turns while it drives: go straight only when the half diagonal clears the frame
            if (!StaticKeepOuts.segmentHitsHive(sx, sy, gx, gy, StaticKeepOuts.HALF_DIAGONAL_M)) {
                add(gx, gy, sx, sy);
                return count;
            }
            double ex = exitX(sx, sy, grow);
            double ey = exitY(sx, sy, grow);
            if (StaticKeepOuts.insideHive(sx, sy, 0.0)) {
                // Under the frame: leave through the middle of the open side, clear of the corner legs.
                if (ey != sy) {
                    ex = clampExit(ex, StaticKeepOuts.HIVE_CX_M, StaticKeepOuts.LEG_DX_M);
                } else {
                    ey = clampExit(ey, StaticKeepOuts.HIVE_CY_M, StaticKeepOuts.LEG_DY_M);
                }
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

    private void around(double sx, double sy, double tx, double ty, double grow) {
        double hx = StaticKeepOuts.HIVE_HALF_X_M + grow + CORNER_PAD_M;
        double hy = StaticKeepOuts.HIVE_HALF_Y_M + grow + CORNER_PAD_M;
        double best = Double.POSITIVE_INFINITY;
        int bestA = -2;
        int bestDir = 0;
        int bestN = 0;
        boolean bestClear = false;
        // n corners from corner a, stepping dir around the ring (n 0: straight).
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
                    if (clear && !bestClear || clear == bestClear && len < best) {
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

    /** The leg passes within a circle's radius. */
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

    /** Keeps a coordinate along the exit face between the two legs of that side. */
    private static double clampExit(double v, double c, double legD) {
        double room = Math.max(0.0, legD - StaticKeepOuts.HALF_DIAGONAL_M - StaticKeepOuts.LEG_HALF_M - CORNER_PAD_M);
        return Math.max(c - room, Math.min(c + room, v));
    }

    /** The point just outside the grown frame's nearest face, straight out along that face's normal. */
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
