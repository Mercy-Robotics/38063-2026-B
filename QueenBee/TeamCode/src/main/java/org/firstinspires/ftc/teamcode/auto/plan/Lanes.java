package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Lane pickups (AUTONOMY.md 4.5 and 6.1 items 2, 3, 5): a straight drive with the intake on from a start pose to an end
 * pose, heading fixed. The planner and the executor compute the same geometry from the same snapshot and config, so a
 * {@code COLLECT_*} task carries only its end pose and target id. RED frame, meters. Pure, allocation-free.
 * <ul>
 *   <li>{@link #GARDEN}: the wall sweep from the GL start to the corner, left side on the audience wall, facing the
 *   alliance wall.</li>
 *   <li>{@link #PARTNER_DROP}: the P6 donor's row, taken front-on (the full-width intake is wider than a 4-ball row): the
 *   robot faces the row's left normal, its front face stops at the balls' centers.</li>
 *   <li>{@link #WALL_ROW}: balls along the audience wall centerward of the GARDEN, swept like the GARDEN.</li>
 * </ul>
 */
public final class Lanes {
    public static final int GARDEN = 0;
    public static final int PARTNER_DROP = 1;
    public static final int WALL_ROW = 2;
    public static final int COUNT = 3;
    /** Run-up before a lane at the sweep speed (m). */
    public static final double APPROACH_M = 0.25;
    /** Balls in a staged row. */
    public static final int ROW_BALLS = 4;
    /** Row spacing (m): touching POLLEN. */
    public static final double SPACING_M = FieldConfig.PIECE_POLLEN_DIAMETER_M;
    /** Out indices of {@link #lane}. */
    public static final int SX = 0;
    public static final int SY = 1;
    public static final int EX = 2;
    public static final int EY = 3;
    public static final int H = 4;
    public static final int LEN = 5;
    public static final int OUT_LEN = 6;

    private Lanes() {
    }

    /**
     * The lane's start pose, end pose, heading, and sweep length into {@code out} ({@link #OUT_LEN} values). False when
     * the lane is unknown (no wall row seen).
     */
    public static boolean lane(int id, WorldSnapshot s, PlannerConfig c, double[] out) {
        switch (id) {
            case GARDEN:
                set(out, PlanField.GARDEN_START_X, PlanField.GARDEN_START_Y, PlanField.GARDEN_END_X,
                        PlanField.GARDEN_END_Y, PlanField.GARDEN_H);
                return true;
            case PARTNER_DROP: {
                double ux = StrictMath.cos(c.p6RowHeadingRad);
                double uy = StrictMath.sin(c.p6RowHeadingRad);
                double mx = c.p6RowXM + ux * SPACING_M * (ROW_BALLS - 1) / 2.0;
                double my = c.p6RowYM + uy * SPACING_M * (ROW_BALLS - 1) / 2.0;
                if (s != null && !Double.isNaN(s.partnerDropX)) {
                    mx = s.partnerDropX;
                    my = s.partnerDropY;
                }
                // face the row's left normal (the donor stands on the far side)
                double h = c.p6RowHeadingRad + StrictMath.PI / 2.0;
                double nx = StrictMath.cos(h);
                double ny = StrictMath.sin(h);
                double ex = mx - nx * QbConfig.Size.EXTENT_FRONT_M;
                double ey = my - ny * QbConfig.Size.EXTENT_FRONT_M;
                // keep the body off the alliance wall
                double minX = Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_FRONT_M) + 0.0127;
                if (ex < minX) {
                    ex = minX;
                }
                set(out, ex - nx * APPROACH_M, ey - ny * APPROACH_M, ex, ey, h);
                if (out[SX] < minX) {
                    out[SX] = minX;
                }
                return true;
            }
            case WALL_ROW: {
                if (s == null || s.wallRowExp < 0.5 || Double.isNaN(s.wallRowXMin)) {
                    return false;
                }
                double y = PlanField.GARDEN_START_Y;
                double ex = s.wallRowXMin + QbConfig.Size.EXTENT_FRONT_M;
                double sx = Math.min(PlanField.CENTER_X_LIMIT_M, s.wallRowXMax + QbConfig.Size.EXTENT_FRONT_M + APPROACH_M);
                if (sx < ex + APPROACH_M) {
                    sx = ex + APPROACH_M;
                }
                set(out, sx, y, ex, y, StrictMath.PI);
                return true;
            }
            default:
                return false;
        }
    }

    private static void set(double[] out, double sx, double sy, double ex, double ey, double h) {
        out[SX] = sx;
        out[SY] = sy;
        out[EX] = ex;
        out[EY] = ey;
        out[H] = h;
        double dx = ex - sx;
        double dy = ey - sy;
        out[LEN] = StrictMath.sqrt(dx * dx + dy * dy);
    }

    /** The expected balls a lane holds in a snapshot (its availability applied by the caller). */
    public static double expected(int id, WorldSnapshot s) {
        switch (id) {
            case GARDEN:
                return s.gardenExp;
            case PARTNER_DROP:
                return s.partnerDropExp;
            case WALL_ROW:
                return s.wallRowExp;
            default:
                return 0.0;
        }
    }
}
