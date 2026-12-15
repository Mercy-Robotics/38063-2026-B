package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The TeleOp park-time estimate {@code T_park_p90} (AUTO-PLANNER.md 12.3; M5-PLAN.md G12, until the M7 {@code LegGraph}
 * and {@code RoadPlanner}):
 * <pre>
 * T_park_p90 = TIME_P90_FACTOR x drive(route from p + 0.8 s x v to the spot)
 *            + lift-down time (lift up) + shovel retract (shovel out) + FLOWER exit (a pull running) + PARK_SETTLE_S
 * </pre>
 * The drive time is a trapezoid per leg at the {@link AccelCaps} limit (the smallest side of the box at the lift key,
 * so the estimate never undercounts) and the park cruise speed {@link #CRUISE_POWER} x {@code FULL_POWER_SPEED_MPS}.
 * The route is straight, or around the HIVE frame keep-out (grown by the robot's swept radius) when the straight line
 * crosses it: by one corner (two legs), or by two corners of one side when the spot is across the keep-out (three
 * legs); each leg a full trapezoid (a stop at each corner, so again never an undercount).
 * Tunables through the step-3 view ({@code Assist.TIME_P90_FACTOR}, {@code Assist.PARK_SETTLE_S},
 * {@code DriveAccel.FULL_POWER_SPEED_MPS}, {@code Shovel.MOVE_TIMEOUT_S}). Field frame F, SI. Pure, allocation-free.
 */
public final class ParkTimer {
    /** The pose is predicted this far ahead from the measured velocity (AUTO-PLANNER.md 12.3). */
    public static final double PREDICT_S = 0.8;
    /** The park drive's cruise power [TUNE with the forced park's speed cap]. */
    public static final double CRUISE_POWER = 0.8;
    /** Lift-down speed used for the estimate (m/s): half the lift's free speed [est]. */
    public static final double LIFT_DOWN_MPS = 0.5 * QbConfig.Lift.FREE_SPEED_MPS;
    /** Lift settle after it reads down (s) [est]. */
    public static final double LIFT_SETTLE_S = 0.2;
    /** Backing a docked robot off the FLOWER before the retract (s) [est, VERIFY SHOVEL-v2]. */
    public static final double FLOWER_BACK_OFF_S = 0.8;
    /** The robot's swept radius used to grow the HIVE keep-out (m). */
    public static final double SWEPT_M = ShotSpots.HALF_DIAGONAL_M;

    private final TuningView view;
    private final AccelCaps caps;
    private final int slotFactor;
    private final int slotSettle;
    private final int slotFullSpeed;
    private final int slotRetract;

    // the last route (for the forced park's drive and tests)
    private boolean viaCorner;
    private int corners;
    private final double[] cornerXs = new double[2];
    private final double[] cornerYs = new double[2];
    private double driveS;
    private double distanceM;

    public ParkTimer(TuningView view, AccelCaps caps) {
        this.view = view;
        this.caps = caps;
        slotFactor = view.slotOf("Assist.TIME_P90_FACTOR", 0);
        slotSettle = view.slotOf("Assist.PARK_SETTLE_S", 0);
        slotFullSpeed = view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
        slotRetract = view.slotOf("Shovel.MOVE_TIMEOUT_S", 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** The time-of-flight factor (1.15). */
    public double factor() {
        return tuned(slotFactor, 1.15);
    }

    public double settleS() {
        return tuned(slotSettle, 0.3);
    }

    /** The shovel retract time used for the estimate: its move timeout (s; a bound on a good move). */
    public double retractS() {
        return tuned(slotRetract, 1.0);
    }

    /** The cruise speed (m/s). */
    public double cruiseMps() {
        return CRUISE_POWER * tuned(slotFullSpeed, QbConfig.Drive.FREE_SPEED_MPS);
    }

    /** The acceleration used (m/s^2): the smallest side of the box at lift key {@code s}. */
    public double accel(double s) {
        double a = Double.POSITIVE_INFINITY;
        a = Math.min(a, caps.alongRobot(s, 1.0, 0.0));
        a = Math.min(a, caps.alongRobot(s, -1.0, 0.0));
        a = Math.min(a, caps.alongRobot(s, 0.0, 1.0));
        a = Math.min(a, caps.alongRobot(s, 0.0, -1.0));
        return a;
    }

    /** Rest-to-rest trapezoid time over {@code d} at speed {@code v} and acceleration {@code a} (s). */
    public static double trapezoid(double d, double v, double a) {
        if (!(d > 0.0)) {
            return 0.0;
        }
        if (!(a > 0.0) || !(v > 0.0)) {
            return Double.POSITIVE_INFINITY;
        }
        double dRamp = v * v / a; // accelerate plus brake
        if (d <= dRamp) {
            return 2.0 * StrictMath.sqrt(d / a);
        }
        return 2.0 * v / a + (d - dRamp) / v;
    }

    /**
     * The p90 park time (s) from pose (x, y) moving at (vx, vy) to the spot (sx, sy).
     *
     * @param liftKey      the {@link AccelCaps#liftKey} (1 when the lift is up or unknown)
     * @param liftM        the lift height (m; NaN: unknown, the full travel is assumed)
     * @param liftUp       the lift is not down
     * @param shovelOut    the shovel is out of STOW and GATE
     * @param flowerActive a FLOWER pull is docked or draining (the back-off comes first)
     */
    public double pTime(double x, double y, double vx, double vy, double sx, double sy, double liftKey, double liftM,
                        boolean liftUp, boolean shovelOut, boolean flowerActive) {
        double px = x + (finite(vx) ? vx : 0.0) * PREDICT_S;
        double py = y + (finite(vy) ? vy : 0.0) * PREDICT_S;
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
        double total = factor() * t + settleS();
        if (liftUp) {
            double h = finite(liftM) ? Math.max(0.0, liftM) : QbConfig.Lift.TRAVEL_M;
            total += h / LIFT_DOWN_MPS + LIFT_SETTLE_S;
        }
        if (flowerActive) {
            total += FLOWER_BACK_OFF_S + retractS();
        } else if (shovelOut) {
            total += retractS();
        }
        return total;
    }

    /** Plans the straight, one-corner, or two-corner route from (px, py) to (sx, sy); read with {@link #viaCorner()}. */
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
        // one corner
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
        // two corners of one side (the spot across the keep-out)
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                int diff = i ^ j;
                if (diff != 1 && diff != 2) {
                    continue; // adjacent corners only (one side of the box)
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
        if (best == Double.POSITIVE_INFINITY) {
            // the start or the spot is inside the grown keep-out: count it straight
            viaCorner = false;
            corners = 0;
        } else {
            distanceM = best;
        }
    }

    private static double cornerX(int i, double x0, double x1, double eps) {
        return (i & 1) == 0 ? x0 - eps : x1 + eps;
    }

    private static double cornerY(int i, double y0, double y1, double eps) {
        return (i & 2) == 0 ? y0 - eps : y1 + eps;
    }

    /** True when the open segment (x0, y0)-(x1, y1) passes through the inside of the box (Liang-Barsky). */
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

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** The last route went around a corner. */
    public boolean viaCorner() {
        return viaCorner;
    }

    /** Corners on the last route (0, 1, or 2). */
    public int corners() {
        return corners;
    }

    /** Corner {@code i} of the last route (F). */
    public double cornerX(int i) {
        return cornerXs[i];
    }

    public double cornerY(int i) {
        return cornerYs[i];
    }

    /** The last route's length (m). */
    public double distanceM() {
        return distanceM;
    }

    /** The last route's drive time before the factor (s). */
    public double driveS() {
        return driveS;
    }
}
