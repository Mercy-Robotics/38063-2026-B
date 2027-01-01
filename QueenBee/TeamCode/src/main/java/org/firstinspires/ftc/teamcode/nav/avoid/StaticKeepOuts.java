package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The static keep-outs shared by the paths, the assist detours, and the avoidance filter: the HIVE frame, its legs, the
 * walls, and the FLOWER axes, from the game manual's {@code FieldConfig}. Field frame F, meters. Allocation-free.
 */
public final class StaticKeepOuts {
    /** The swept radius of our footprint (m). */
    public static final double HALF_DIAGONAL_M = StrictMath.hypot(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
    /** Our largest half side (m). */
    public static final double HALF_SIDE_M = Math.max(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
    /** The HIVE frame's center and half sizes (manual 9.6). */
    public static final double HIVE_CX_M = FieldFrames.HALF_M;
    public static final double HIVE_CY_M = FieldFrames.HALF_M;
    public static final double HIVE_HALF_X_M = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M;
    public static final double HIVE_HALF_Y_M = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M;
    /** Half a leg's side, and the legs' offsets from the frame center (the frame corners). */
    public static final double LEG_HALF_M = 0.5 * FieldConfig.HIVE_LEG_SIZE_M;
    public static final double LEG_DX_M = HIVE_HALF_X_M - LEG_HALF_M;
    public static final double LEG_DY_M = HIVE_HALF_Y_M - LEG_HALF_M;
    /** Extra room kept around the HIVE frame (m). */
    public static final double HIVE_MARGIN_M = 0.05;
    private static final double[] FLOWER_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    private static final double[] FLOWER_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};

    private StaticKeepOuts() {
    }

    /** How far the robot center keeps off the HIVE frame. */
    public static double hiveGrowM(double marginM) {
        return HALF_DIAGONAL_M + Math.max(0.0, marginM);
    }

    /** Center x of leg {@code i}, in order (-,-), (+,-), (+,+), (-,+). */
    public static double legX(int i) {
        return HIVE_CX_M + (i == 1 || i == 2 ? LEG_DX_M : -LEG_DX_M);
    }

    public static double legY(int i) {
        return HIVE_CY_M + (i >= 2 ? LEG_DY_M : -LEG_DY_M);
    }

    /** Strictly inside the HIVE frame grown by {@code grow} on every side. */
    public static boolean insideHive(double x, double y, double grow) {
        return Math.abs(x - HIVE_CX_M) < HIVE_HALF_X_M + grow && Math.abs(y - HIVE_CY_M) < HIVE_HALF_Y_M + grow;
    }

    /**
     * Signed distance from (x, y) to the HIVE frame grown by {@code grow} (m): positive outside, negative inside (the
     * depth to the nearest face).
     */
    public static double hiveDistance(double x, double y, double grow) {
        double dx = Math.abs(x - HIVE_CX_M) - (HIVE_HALF_X_M + grow);
        double dy = Math.abs(y - HIVE_CY_M) - (HIVE_HALF_Y_M + grow);
        if (dx > 0.0 && dy > 0.0) {
            return StrictMath.hypot(dx, dy);
        }
        return Math.max(dx, dy);
    }

    /** The outward unit normal of the grown HIVE frame at the point nearest (x, y), into {@code out[0..1]}. */
    public static void hiveNormal(double x, double y, double grow, double[] out) {
        double rx = x - HIVE_CX_M;
        double ry = y - HIVE_CY_M;
        double dx = Math.abs(rx) - (HIVE_HALF_X_M + grow);
        double dy = Math.abs(ry) - (HIVE_HALF_Y_M + grow);
        double sx = rx >= 0.0 ? 1.0 : -1.0;
        double sy = ry >= 0.0 ? 1.0 : -1.0;
        if (dx > 0.0 && dy > 0.0) {
            double d = StrictMath.hypot(dx, dy);
            out[0] = sx * dx / d;
            out[1] = sy * dy / d;
        } else if (dx > dy) {
            out[0] = sx;
            out[1] = 0.0;
        } else {
            out[0] = 0.0;
            out[1] = sy;
        }
    }

    /** The segment passes through the HIVE frame grown by {@code grow} (Liang-Barsky). */
    public static boolean segmentHitsHive(double x0, double y0, double x1, double y1, double grow) {
        double hx = HIVE_HALF_X_M + grow;
        double hy = HIVE_HALF_Y_M + grow;

        double t0 = 0.0;
        double t1 = 1.0;
        double dx = x1 - x0;
        double dy = y1 - y0;
        for (int i = 0; i < 4; i++) {
            double p = i == 0 ? -dx : i == 1 ? dx : i == 2 ? -dy : dy;
            double q = i == 0 ? x0 - (HIVE_CX_M - hx) : i == 1 ? (HIVE_CX_M + hx) - x0
                    : i == 2 ? y0 - (HIVE_CY_M - hy) : (HIVE_CY_M + hy) - y0;
            if (p == 0.0) {
                if (q <= 0.0) {
                    return false;
                }
            } else {
                double r = q / p;
                if (p < 0.0) {
                    if (r > t0) {
                        t0 = r;
                    }
                } else if (r < t1) {
                    t1 = r;
                }
                if (t0 >= t1) {
                    return false;
                }
            }
        }
        return true;
    }

    /** From (x, y) to the nearest FLOWER's axis (m). */
    public static double nearestFlowerM(double x, double y) {
        double d = Double.POSITIVE_INFINITY;
        for (int f = 0; f < FLOWER_X.length; f++) {
            d = Math.min(d, StrictMath.hypot(x - FLOWER_X[f], y - FLOWER_Y[f]));
        }
        return d;
    }

    /** FLOWER {@code f}'s axis: 0 red wall, 1 rear, 2 blue wall, 3 audience. */
    public static double flowerX(int f) {
        return FLOWER_X[f];
    }

    public static double flowerY(int f) {
        return FLOWER_Y[f];
    }

    /** (x, y) is at least {@code margin} inside the rails. */
    public static boolean insideField(double x, double y, double margin) {
        double lo = FieldConfig.FIELD_RAIL_INSET_M + margin;
        double hi = FieldFrames.SIZE_M - FieldConfig.FIELD_RAIL_INSET_M - margin;
        return x >= lo && x <= hi && y >= lo && y <= hi;
    }
}
