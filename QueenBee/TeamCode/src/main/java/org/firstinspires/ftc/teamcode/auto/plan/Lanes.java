package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Lane pickups: a straight drive with the intake on, heading fixed. The planner and the executor compute the same
 * geometry from the same snapshot, so a task carries only its end pose and lane id. RED frame, meters. Pure,
 * allocation-free. <ul> <li>{@link #GARDEN}: the wall sweep from the start to the corner.</li> <li>{@link
 * #PARTNER_DROP}: the P6 donor's row, taken front-on; the front face stops at the balls' centers.</li> <li>{@link
 * #WALL_ROW}: balls along the audience wall centerward of the GARDEN.</li> </ul>
 */
public final class Lanes {
    public static final int GARDEN = 0;
    public static final int PARTNER_DROP = 1;
    public static final int WALL_ROW = 2;
    /** Balls near the red wall from mid-field to our LOADING ZONE's end (a robot that did not show leaves its pre-loads there). */
    public static final int LOADING_ROW = 3;
    /** The NECTAR that our first audience TIP drops: it rolls to the audience wall at x 1.20 to 1.51 m [VERIFY: film a first tip]. */
    public static final int SPILL_ROW = 4;
    public static final int SPILL_BALLS = 3;
    public static final double SPILL_X_M = 1.34;
    /** A ball this near the red wall is in the row (m). */
    private static final double ROW_DEPTH_M = 0.25;
    /** Half the mouth's width less a ball's radius (m). */
    private static final double MOUTH_HALF_M = 0.13;
    /** The same for the spill: a ball that only touches the mouth's edge still comes in (m). */
    private static final double SPILL_HALF_M = 0.15;
    /** Nearer the red wall the robot does not fit in front of a ball (m). */
    private static final double SPILL_MIN_X_M = 0.35;
    /** Run-up before a lane (m). */
    public static final double APPROACH_M = 0.25;
    /** The partner row's run-in (m): from the field side, as the red-wall FLOWER stands right behind the end pose. */
    private static final double DROP_IN_X_M = 0.36;
    private static final double DROP_IN_Y_M = 0.15;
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

    /** Writes the lane's {@link #OUT_LEN} values; false when the lane is unknown (no wall row seen). */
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
                set(out, ex + DROP_IN_X_M, ey - DROP_IN_Y_M, ex, ey, h);
                return true;
            }
case WALL_ROW:
    return s != null && wallRow(s.wallRowExp, s.wallRowXMin, s.wallRowXMax, out);
            case SPILL_ROW:
                // front on: along the wall the first NECTAR taken lets the others roll away. The POLLEN beside them stays out
                set(out, SPILL_X_M, PlanField.GARDEN_START_Y + 0.15, SPILL_X_M, PlanField.GARDEN_START_Y,
                        -StrictMath.PI / 2.0);
                return true;
            case LOADING_ROW:
                return s != null && loadingRow(s, out) > 0;
            default:
                return false;
        }
    }

    /** Where along the audience wall one front-on drive takes the most tracked own NECTAR: x into out[0]; returns how many. */
    public static int spillLeft(WorldSnapshot s, double[] out) {
        int most = 0;
        for (int i = 0; i < s.ballCount; i++) {
            double far = 0.0;
            int n = 0;
            for (int j = 0; inSpill(s, i) && j < s.ballCount; j++) {
                double right = s.ballX[j] - s.ballX[i];
                if (inSpill(s, j) && right >= 0.0 && right <= 2.0 * SPILL_HALF_M) {
                    far = Math.max(far, right);
                    n++;
                }
            }
            if (n > most) {
                most = n;
                out[0] = s.ballX[i] + far / 2.0;
            }
        }
        return most;
    }

    private static boolean inSpill(WorldSnapshot s, int i) {
        return s.ballKind[i] == WorldSnapshot.KIND_NECTAR_RED && s.ballY[i] < ROW_DEPTH_M
                && s.ballX[i] > SPILL_MIN_X_M && s.ballX[i] < PlanField.HALF_M;
    }

    /** The front-on drive onto the LOADING ZONE's wall row, and how many of its balls the mouth spans. */
    static int loadingRow(WorldSnapshot s, double[] out) {
        double best = 0.0;
        int most = 0;
        for (int i = 0; i < s.ballCount; i++) {
            if (!inLoadingRow(s, i)) {
                continue;
            }
            double sum = 0.0;
            int n = 0;
            for (int j = 0; j < s.ballCount; j++) {
                double up = s.ballY[j] - s.ballY[i];
                if (inLoadingRow(s, j) && up >= 0.0 && up <= 2.0 * MOUTH_HALF_M) {
                    sum += s.ballY[j];
                    n++;
                }
            }
            if (n > most) {
                most = n;
                best = sum / n;
            }
        }
        double ex = 0.5 * SPACING_M + QbConfig.Size.EXTENT_FRONT_M + 0.0127;
        set(out, ex + APPROACH_M, best, ex, best, StrictMath.PI);
        return most;
    }

    private static boolean inLoadingRow(WorldSnapshot s, int i) {
        // no NECTAR is entered in AUTO (G401): this row is a no-show's POLLEN
        return s.ballKind[i] != WorldSnapshot.KIND_NECTAR_BLUE && s.ballKind[i] != WorldSnapshot.KIND_NECTAR_RED
                && s.ballX[i] < ROW_DEPTH_M
                && s.ballY[i] > PlanField.HALF_M && s.ballY[i] < FieldConfig.ZONE_LOADING_RED_Y_MAX_M;
    }

/** The wall row's lane over balls from {@code xMin} to {@code xMax}; false with under half a ball expected. */
static boolean wallRow(double balls, double xMin, double xMax, double[] out) {
    if (balls < 0.5 || Double.isNaN(xMin)) {
        return false;
    }
    double y = PlanField.GARDEN_START_Y;
    double ex = xMin + QbConfig.Size.EXTENT_FRONT_M;
    double sx = Math.min(PlanField.CENTER_X_LIMIT_M, xMax + QbConfig.Size.EXTENT_FRONT_M + APPROACH_M);
    set(out, Math.max(sx, ex + APPROACH_M), y, ex, y, StrictMath.PI);
    return true;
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
}
