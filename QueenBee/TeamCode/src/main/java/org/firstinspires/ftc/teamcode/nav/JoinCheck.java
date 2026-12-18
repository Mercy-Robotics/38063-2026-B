package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The straight-join check (AUTO-PLANNER.md 10.2; AUTONOMY.md 7): is the straight segment from a live pose to a point
 * clear of the inflated keep-outs (the HIVE frame grown by our half diagonal plus a margin, the field walls by our half
 * diagonal, the AUTO center-line margin G402, and up to {@link #MAX_CIRCLES} robot circles)? The nearest clear node of a
 * {@link LegLibrary} within {@link #JOIN_MAX_M} is the join. Fixed arrays, no allocation; one instance per user.
 */
public final class JoinCheck {
    /** Circles held at most (the robot tracks). */
    public static final int MAX_CIRCLES = 4;
    /** A join farther than this (30 in) fails the task with NO_PATH (AUTO-PLANNER.md 10.2). */
    public static final double JOIN_MAX_M = 0.762;
    /** The AUTO center-line margin (0.5 in, G402). */
    public static final double CENTER_MARGIN_M = 0.0127;
    /** Wall clearance: our half diagonal; a path point closer to a wall than this would touch it while turning. */
    public static final double WALL_CLEAR_M = StaticKeepOuts.HALF_SIDE_M;

    private final double[] cx = new double[MAX_CIRCLES];
    private final double[] cy = new double[MAX_CIRCLES];
    private final double[] cr = new double[MAX_CIRCLES];
    private int circles;
    private double hiveGrow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
    private boolean autoPeriod;
    private boolean red = true;

    /** The keep-out set for the next checks. */
    public void setup(double hiveGrowM, boolean autoPeriod, boolean red) {
        this.hiveGrow = hiveGrowM;
        this.autoPeriod = autoPeriod;
        this.red = red;
        circles = 0;
    }

    /** Adds a robot circle (center, keep-out radius already including our size). Returns false when full. */
    public boolean addCircle(double x, double y, double r) {
        if (circles >= MAX_CIRCLES || !(r > 0.0)) {
            return false;
        }
        cx[circles] = x;
        cy[circles] = y;
        cr[circles] = r;
        circles++;
        return true;
    }

    public int circleCount() {
        return circles;
    }

    /** True when the straight segment (x0, y0) to (x1, y1) is clear of every keep-out. */
    public boolean clear(double x0, double y0, double x1, double y1) {
        if (!finite(x0) || !finite(y0) || !finite(x1) || !finite(y1)) {
            return false;
        }
        if (!StaticKeepOuts.insideField(x1, y1, WALL_CLEAR_M)) {
            return false;
        }
        if (StaticKeepOuts.segmentHitsHive(x0, y0, x1, y1, hiveGrow)) {
            return false;
        }
        if (autoPeriod) {
            double limit = FieldFrames.HALF_M + (red ? -1.0 : 1.0) * (CENTER_MARGIN_M + StaticKeepOuts.HALF_SIDE_M);
            // a segment's extreme x is at an end; a start already across may still come back
            if (red ? x1 > limit : x1 < limit) {
                return false;
            }
        }
        for (int i = 0; i < circles; i++) {
            if (segmentCircle(x0, y0, x1, y1, cx[i], cy[i], cr[i])) {
                return false;
            }
        }
        return true;
    }

    /**
     * The nearest node of {@code lib} with a clear straight join from (x, y) within {@link #JOIN_MAX_M}, skipping nodes
     * blocked in {@code blocks} at {@code tS} (null: none); -1 when none.
     */
    public int nearestClearNode(LegLibrary lib, double x, double y, BlockMap blocks, double tS) {
        int best = -1;
        double bestD = JOIN_MAX_M;
        for (int i = 0; i < LegLibrary.NODES; i++) {
            double d = StrictMath.hypot(lib.nodeX(i) - x, lib.nodeY(i) - y);
            if (d > bestD || blocks != null && blocks.nodeBlocked(i, tS)) {
                continue;
            }
            if (clear(x, y, lib.nodeX(i), lib.nodeY(i))) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    /** True when the segment passes within r of (px, py). */
    public static boolean segmentCircle(double x0, double y0, double x1, double y1, double px, double py, double r) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double len2 = dx * dx + dy * dy;
        double t = len2 > 1e-12 ? ((px - x0) * dx + (py - y0) * dy) / len2 : 0.0;
        t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
        double qx = x0 + t * dx - px;
        double qy = y0 + t * dy - py;
        return qx * qx + qy * qy < r * r;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
