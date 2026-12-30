package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The p90 park time: TIME_P90_FACTOR times the drive time from the predicted pose, plus lift-down, shovel retract,
 * FLOWER exit, and settle. The drive is straight or around the HIVE frame by one or two corners, with a full stop at
 * each corner and the weakest {@link AccelCaps} side, so it never undercounts. From inside the grown keep-out, with the
 * frame itself in the way, it counts the {@link Detour} the drive takes. Field frame F, SI.
 */
public final class ParkTimer {
    static final double TIME_P90_FACTOR = 1.15;
    static final double PARK_SETTLE_S = 0.3;
    /** The shovel retract is counted at its move timeout: a bound on a good move. */
    static final double MOVE_TIMEOUT_S = 1.0; // VERIFY

    /** The pose is predicted this far ahead from the measured velocity. */
    public static final double PREDICT_S = 0.8;
    /** Fraction of full power. */
    public static final double CRUISE_POWER = 0.8;
    /** Half the lift's free speed (est). */
    public static final double LIFT_DOWN_MPS = 0.5 * QbConfig.Lift.FREE_SPEED_MPS;
    /** The last stretch: the end cap stalls the lift, then a gentle push seats it (two still waits of 0.3 s). */
    public static final double LIFT_SETTLE_S = 0.8;
    /** Backing a docked robot off the FLOWER before the retract (est, VERIFY). */
    public static final double FLOWER_BACK_OFF_S = 0.8;
    /** Grows the HIVE keep-out. */
    public static final double SWEPT_M = ShotSpots.HALF_DIAGONAL_M;

    private final AccelCaps caps;

    // the last route
    private boolean viaCorner;
    private int corners;
    final double[] cornerXs = new double[Detour.MAX_POINTS - 1];
    final double[] cornerYs = new double[Detour.MAX_POINTS - 1];
    private final Detour detour = new Detour();
    private double driveS;
    private double distanceM;

    public ParkTimer(AccelCaps caps) {
        this.caps = caps;
    }

    public double cruiseMps() {
        return CRUISE_POWER * AccelCaps.FULL_POWER_SPEED_MPS;
    }

    /** The smallest side of the acceleration box (m/s^2) at lift key {@code s}. */
    public double accel(double s) {
        double a = Double.POSITIVE_INFINITY;
        a = Math.min(a, caps.alongRobot(s, 1.0, 0.0));
        a = Math.min(a, caps.alongRobot(s, -1.0, 0.0));
        a = Math.min(a, caps.alongRobot(s, 0.0, 1.0));
        a = Math.min(a, caps.alongRobot(s, 0.0, -1.0));
        return a;
    }

    /** Rest-to-rest time (s) over {@code d}. */
    public static double trapezoid(double d, double v, double a) {
        if (!(d > 0.0)) {
            return 0.0;
        }
        if (!(a > 0.0) || !(v > 0.0)) {
            return Double.POSITIVE_INFINITY;
        }
        double dRamp = v * v / a;
        if (d <= dRamp) {
            return 2.0 * StrictMath.sqrt(d / a);
        }
        return 2.0 * v / a + (d - dRamp) / v;
    }

    /**
     * The p90 park time (s) from (x, y) moving at (vx, vy) to (sx, sy).
     * @param liftM NaN: the full travel is assumed
     * @param flowerActive a FLOWER pull is docked or draining, so the back-off comes first
     */
    public double pTime(double x, double y, double vx, double vy, double sx, double sy, double liftKey, double liftM,
                        boolean liftUp, boolean shovelOut, boolean flowerActive) {
        double px = x + (Double.isFinite(vx) ? vx : 0.0) * PREDICT_S;
        double py = y + (Double.isFinite(vy) ? vy : 0.0) * PREDICT_S;
        route(px, py, sx, sy);
        double a = accel(liftKey);
        double v = cruiseMps();
        double t = 0.0;
        double fx = px;
        double fy = py;
        for (int i = 0; i < corners; i++) {
            t += trapezoid(StrictMath.hypot(cornerXs[i] - fx, cornerYs[i] - fy), v, a);
            fx = cornerXs[i];
            fy = cornerYs[i];
        }
        t += trapezoid(StrictMath.hypot(sx - fx, sy - fy), v, a);
        driveS = t;
        double total = TIME_P90_FACTOR * t + PARK_SETTLE_S;
        if (liftUp) {
            double h = Double.isFinite(liftM) ? Math.max(0.0, liftM) : QbConfig.Lift.TRAVEL_M;
            total += h / LIFT_DOWN_MPS + LIFT_SETTLE_S;
        }
        if (flowerActive) {
            total += FLOWER_BACK_OFF_S + MOVE_TIMEOUT_S;
        } else if (shovelOut) {
            total += MOVE_TIMEOUT_S;
        }
        return total;
    }

    /** Plans the straight, one-corner, or two-corner route, or the drive's detour. */
    public void route(double px, double py, double sx, double sy) {
        double hx = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M + SWEPT_M;
        double hy = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M + SWEPT_M;
        double c = FieldFrames.HALF_M;
        double x0 = c - hx;
        double y0 = c - hy;
        double x1 = c + hx;
        double y1 = c + hy;
        corners = 0;
        viaCorner = segmentHitsBox(px, py, sx, sy, x0, y0, x1, y1);
        distanceM = StrictMath.hypot(sx - px, sy - py);
        if (!viaCorner) {
            return;
        }
        double eps = 1e-6;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double kx = cornerX(i, x0, x1, eps);
            double ky = cornerY(i, y0, y1, eps);
            if (segmentHitsBox(px, py, kx, ky, x0, y0, x1, y1) || segmentHitsBox(kx, ky, sx, sy, x0, y0, x1, y1)) {
                continue;
            }
            double d = StrictMath.hypot(kx - px, ky - py) + StrictMath.hypot(sx - kx, sy - ky);
            if (d < best) {
                best = d;
                corners = 1;
                cornerXs[0] = kx;
                cornerYs[0] = ky;
            }
        }
        // two corners of one side: the spot is across the keep-out
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                int diff = i ^ j;
                if (diff != 1 && diff != 2) {
                    continue; // only adjacent corners
                }
                double ax = cornerX(i, x0, x1, eps);
                double ay = cornerY(i, y0, y1, eps);
                double bx = cornerX(j, x0, x1, eps);
                double by = cornerY(j, y0, y1, eps);
                if (segmentHitsBox(px, py, ax, ay, x0, y0, x1, y1) || segmentHitsBox(bx, by, sx, sy, x0, y0, x1, y1)) {
                    continue;
                }
                double d = StrictMath.hypot(ax - px, ay - py) + StrictMath.hypot(bx - ax, by - ay)
                        + StrictMath.hypot(sx - bx, sy - by);
                if (d < best) {
                    best = d;
                    corners = 2;
                    cornerXs[0] = ax;
                    cornerYs[0] = ay;
                    cornerXs[1] = bx;
                    cornerYs[1] = by;
                }
            }
        }
        if (best != Double.POSITIVE_INFINITY) {
            distanceM = best;
            return;
        }
        // the start or the spot is inside the grown keep-out: count it straight, unless the frame itself is in the way
        // shortcut: a line that only grazes the frame stays counted straight; count its way out if such starts run late
        viaCorner = false;
        corners = 0;
        if (StaticKeepOuts.segmentHitsHive(px, py, sx, sy, 0.0)) {
            detour.plan(px, py, sx, sy, StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M));
            corners = detour.count() - 1;
            for (int i = 0; i < corners; i++) {
                cornerXs[i] = detour.x(i);
                cornerYs[i] = detour.y(i);
            }
            viaCorner = corners > 0;
            distanceM = detour.length();
        }
    }

    private static double cornerX(int i, double x0, double x1, double eps) {
        return (i & 1) == 0 ? x0 - eps : x1 + eps;
    }

    private static double cornerY(int i, double y0, double y1, double eps) {
        return (i & 2) == 0 ? y0 - eps : y1 + eps;
    }

    /** True when the open segment (x0, y0)-(x1, y1) passes inside the box (Liang-Barsky). */
    static boolean segmentHitsBox(double x0, double y0, double x1, double y1, double minX, double minY, double maxX,
                                  double maxY) {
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
                    q = x0 - minX;
                    break;
                case 1:
                    p = dx;
                    q = maxX - x0;
                    break;
                case 2:
                    p = -dy;
                    q = y0 - minY;
                    break;
                default:
                    p = dy;
                    q = maxY - y0;
                    break;
            }
            if (Math.abs(p) < 1e-12) {
                if (q <= 0.0) {
                    return false;
                }
            } else {
                double r = q / p;
                if (p < 0.0) {
                    t0 = Math.max(t0, r);
                } else {
                    t1 = Math.min(t1, r);
                }
            }
        }
        return t1 - t0 > 1e-9;
    }

    public boolean viaCorner() {
        return viaCorner;
    }

    /** Turns on the last route (0 to 2; more on a detour). */
    public int corners() {
        return corners;
    }

    /** The last route's length. */
    public double distanceM() {
        return distanceM;
    }

    public double driveS() {
        return driveS;
    }
}
