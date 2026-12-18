package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Driving helpers for the agent policies (AUTONOMY.md 11.1): a proportional go-to with a speed cap, an arrival check,
 * and a detour around the HIVE frame (the agents drive around it, not under it). Field frame F, m and rad. Static
 * helpers only; no state, no allocation.
 */
public final class Steer {
    /** Position gain (1/s) and heading gain (1/s). */
    public static final double KP = 3.0;
    public static final double KTH = 4.0;
    /** Detour margin past the HIVE frame (m). */
    public static final double HIVE_MARGIN_M = 0.08;

    private Steer() {
    }

    /** Wraps an angle to (-pi, pi]. */
    public static double wrap(double a) {
        double r = a % (2.0 * StrictMath.PI);
        if (r > StrictMath.PI) {
            r -= 2.0 * StrictMath.PI;
        } else if (r <= -StrictMath.PI) {
            r += 2.0 * StrictMath.PI;
        }
        return r;
    }

    /** A field velocity toward (tx, ty) at most {@code maxMps}, and a turn toward {@code th}, into {@code out[0..2]}. */
    public static void to(SimAgent a, double tx, double ty, double th, double maxMps, double[] out) {
        double dx = tx - a.xM;
        double dy = ty - a.yM;
        double d = Math.sqrt(dx * dx + dy * dy);
        double v = Math.min(maxMps, KP * d);
        out[0] = d > 1e-9 ? dx / d * v : 0.0;
        out[1] = d > 1e-9 ? dy / d * v : 0.0;
        out[2] = KTH * wrap(th - a.headingRad);
    }

    /** As {@link #to}, around the HIVE frame when the straight line would cross it. */
    public static void around(SimAgent a, double tx, double ty, double th, double maxMps, double[] out,
                              double[] scratch) {
        if (detour(a.xM, a.yM, tx, ty, a.halfSideM, scratch)) {
            to(a, scratch[0], scratch[1], th, maxMps, out);
            return;
        }
        to(a, tx, ty, th, maxMps, out);
    }

    /** Stopped: zero command. */
    public static void hold(double[] out) {
        out[0] = 0.0;
        out[1] = 0.0;
        out[2] = 0.0;
    }

    /** True within {@code tolM} of (tx, ty) and {@code tolRad} of {@code th}. */
    public static boolean at(SimAgent a, double tx, double ty, double th, double tolM, double tolRad) {
        return Math.hypot(tx - a.xM, ty - a.yM) <= tolM && Math.abs(wrap(th - a.headingRad)) <= tolRad;
    }

    /**
     * When the segment (x0, y0) to (x1, y1) crosses the HIVE frame inflated by the robot's half side plus
     * {@link #HIVE_MARGIN_M}, writes the frame corner that gives the shortest way around into {@code out[0..1]} and
     * returns true. A start or a target inside the inflated frame gets no detour (a spot at a HIVE face, or a robot
     * that drives out on its own; the contact physics keeps it off the legs).
     */
    public static boolean detour(double x0, double y0, double x1, double y1, double halfSideM, double[] out) {
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double infl = halfSideM + HIVE_MARGIN_M;
        double xl = mid - FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - infl;
        double xh = mid + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + infl;
        double yl = mid - FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - infl;
        double yh = mid + FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + infl;
        if (x0 > xl && x0 < xh && y0 > yl && y0 < yh || x1 > xl && x1 < xh && y1 > yl && y1 < yh) {
            return false;
        }
        if (!crosses(x0, y0, x1, y1, xl, xh, yl, yh)) {
            return false;
        }
        double best = Double.POSITIVE_INFINITY;
        for (int c = 0; c < 4; c++) {
            double cx = (c & 1) == 0 ? xl - 0.01 : xh + 0.01;
            double cy = (c & 2) == 0 ? yl - 0.01 : yh + 0.01;
            if (crosses(x0, y0, cx, cy, xl, xh, yl, yh)) {
                continue;
            }
            double len = Math.hypot(cx - x0, cy - y0) + Math.hypot(x1 - cx, y1 - cy);
            if (len < best) {
                best = len;
                out[0] = cx;
                out[1] = cy;
            }
        }
        return best < Double.POSITIVE_INFINITY;
    }

    /** Liang-Barsky: true when the open segment passes through the rectangle's interior. */
    static boolean crosses(double x0, double y0, double x1, double y1, double xl, double xh, double yl, double yh) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double t0 = 0.0;
        double t1 = 1.0;
        for (int i = 0; i < 4; i++) {
            double p;
            double q;
            switch (i) {
                case 0:
                    p = -dx;
                    q = x0 - xl;
                    break;
                case 1:
                    p = dx;
                    q = xh - x0;
                    break;
                case 2:
                    p = -dy;
                    q = y0 - yl;
                    break;
                default:
                    p = dy;
                    q = yh - y0;
                    break;
            }
            if (p == 0.0) {
                if (q <= 0.0) {
                    return false;
                }
            } else {
                double t = q / p;
                if (p < 0.0) {
                    t0 = Math.max(t0, t);
                } else {
                    t1 = Math.min(t1, t);
                }
            }
        }
        return t1 - t0 > 1e-9;
    }
}
