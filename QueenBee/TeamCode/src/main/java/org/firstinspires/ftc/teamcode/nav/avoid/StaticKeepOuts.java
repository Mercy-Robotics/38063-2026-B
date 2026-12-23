package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The static keep-outs (AUTONOMY.md 7 and 8): one table used by the live paths, the assist detours, the avoidance
 * filter, and (lane B) the camera's static mask. Game-manual values only, through the generated {@code FieldConfig}:
 * <ul>
 *   <li>the HIVE frame base: one frame, 49.46 x 38.95 in, centered on the FIELD (manual 9.6), grown by our half
 *   diagonal plus a margin (the robot center keeps that far off the frame, so no footprint corner reaches a leg);</li>
 *   <li>the four FLOWER bases: circles about each axis of half the bracket length (AUTO-PLANNER.md 5.2);</li>
 *   <li>the walls (the field square less the rail inset);</li>
 *   <li>the AUTO center line (G402): our footprint stays on our half.</li>
 * </ul>
 * Lives in the pure {@code nav/avoid} package so the pure {@code drive}, {@code teleop}, and {@code world} packages can
 * read it ({@code ArchitectureTest}). Field frame F, meters. Pure, allocation-free.
 */
public final class StaticKeepOuts {
    /** The robot's half diagonal (m): the swept radius of the footprint. */
    public static final double HALF_DIAGONAL_M = StrictMath.hypot(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
    /** The robot's largest half side (m). */
    public static final double HALF_SIDE_M = Math.max(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
    /** The HIVE frame's center and half sizes (manual 9.6: centered on the FIELD). */
    public static final double HIVE_CX_M = FieldFrames.HALF_M;
    public static final double HIVE_CY_M = FieldFrames.HALF_M;
    public static final double HIVE_HALF_X_M = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M;
    public static final double HIVE_HALF_Y_M = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M;
    /** Half a HIVE leg's side (m; manual 9.6) and the legs' center offsets from the frame center (the frame corners). */
    public static final double LEG_HALF_M = 0.5 * FieldConfig.HIVE_LEG_SIZE_M;
    public static final double LEG_DX_M = HIVE_HALF_X_M - LEG_HALF_M;
    public static final double LEG_DY_M = HIVE_HALF_Y_M - LEG_HALF_M;
    /** Extra room kept around the HIVE frame (m). */
    public static final double HIVE_MARGIN_M = 0.05;
    /** The HIVE margin when the view lacks {@code HIVE_MARGIN_M} (2 in, AUTONOMY.md 8). */
    public static final double DEFAULT_HIVE_MARGIN_M = 0.0508;
    /** FLOWER keep-out radius about each axis (half the bracket length along the wall). */
    public static final double FLOWER_KEEP_OUT_M = 0.5 * FieldConfig.FLOWER_BRACKET_ALONG_WALL_M;
    /** FLOWERs on the field. */
    public static final int FLOWERS = 4;

    private static final double[] FLOWER_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    private static final double[] FLOWER_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};

    private StaticKeepOuts() {
    }

    /** How far the robot center keeps off the HIVE frame: our half diagonal plus {@code marginM}. */
    public static double hiveGrowM(double marginM) {
        return HALF_DIAGONAL_M + Math.max(0.0, marginM);
    }

    /** Leg {@code i} (0 to 3: (-,-), (+,-), (+,+), (-,+)) center x (F, m). */
    public static double legX(int i) {
        return HIVE_CX_M + (i == 1 || i == 2 ? LEG_DX_M : -LEG_DX_M);
    }

    /** Leg {@code i} center y (F, m). */
    public static double legY(int i) {
        return HIVE_CY_M + (i >= 2 ? LEG_DY_M : -LEG_DY_M);
    }

    /** True strictly inside the HIVE frame grown by {@code grow} on every side. */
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

    /**
     * The outward unit normal of the grown HIVE frame at the point nearest (x, y), into {@code out[0..1]} (the corner's
     * diagonal direction outside a corner, the nearest face's normal inside).
     */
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

    /** True when the segment (x0, y0) to (x1, y1) passes through the HIVE frame grown by {@code grow} (Liang-Barsky). */
    public static boolean segmentHitsHive(double x0, double y0, double x1, double y1, double grow) {
        return segmentHitsBox(x0, y0, x1, y1, HIVE_CX_M, HIVE_CY_M, HIVE_HALF_X_M + grow, HIVE_HALF_Y_M + grow);
    }

    /** Liang-Barsky: true when the segment crosses the open axis-aligned box (center, half sizes). */
    public static boolean segmentHitsBox(double x0, double y0, double x1, double y1, double cx, double cy, double hx,
                                         double hy) {
        double t0 = 0.0;
        double t1 = 1.0;
        double dx = x1 - x0;
        double dy = y1 - y0;
        for (int i = 0; i < 4; i++) {
            double p;
            double q;
            switch (i) {
                case 0:
                    p = -dx;
                    q = x0 - (cx - hx);
                    break;
                case 1:
                    p = dx;
                    q = (cx + hx) - x0;
                    break;
                case 2:
                    p = -dy;
                    q = y0 - (cy - hy);
                    break;
                default:
                    p = dy;
                    q = (cy + hy) - y0;
                    break;
            }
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

    /** FLOWER {@code f}'s axis (F): 0 red wall, 1 rear, 2 blue wall, 3 audience. */
    public static double flowerX(int f) {
        return FLOWER_X[f];
    }

    public static double flowerY(int f) {
        return FLOWER_Y[f];
    }

    /** Distance from (x, y) to the nearest FLOWER base's keep-out circle edge (m; negative inside). */
    public static double flowerDistance(double x, double y) {
        double best = Double.POSITIVE_INFINITY;
        for (int f = 0; f < FLOWERS; f++) {
            double d = StrictMath.hypot(x - FLOWER_X[f], y - FLOWER_Y[f]) - FLOWER_KEEP_OUT_M;
            if (d < best) {
                best = d;
            }
        }
        return best;
    }

    /** True when a robot center at (x, y) keeps {@code margin} of field around it (walls, rail inset). */
    public static boolean insideField(double x, double y, double margin) {
        double lo = FieldConfig.FIELD_RAIL_INSET_M + margin;
        double hi = FieldFrames.SIZE_M - FieldConfig.FIELD_RAIL_INSET_M - margin;
        return x >= lo && x <= hi && y >= lo && y <= hi;
    }

    /**
     * G402 in AUTO: a robot center at x keeps its footprint (half diagonal plus {@code margin}) on its alliance's half
     * (RED: x below the center line; BLUE: above).
     */
    public static boolean ourHalf(double x, boolean red, double margin) {
        double r = HALF_DIAGONAL_M + margin;
        return red ? x + r <= FieldFrames.HALF_M : x - r >= FieldFrames.HALF_M;
    }

    /**
     * True when the robot center at (x, y) is clear of every static keep-out: inside the field by the half diagonal,
     * off the grown HIVE frame, and off every FLOWER base by the half diagonal.
     */
    public static boolean clear(double x, double y, double hiveGrow) {
        return insideField(x, y, HALF_SIDE_M) && !insideHive(x, y, hiveGrow)
                && flowerDistance(x, y) >= HALF_SIDE_M;
    }
}
