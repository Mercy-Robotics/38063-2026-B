package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * The planner's node table (AUTO-PLANNER.md 5.1, AUTONOMY.md 6.1 item 8), in the RED field frame F, meters and radians.
 * The planner works in RED only: {@link WorldSnapshot#fill} turns a BLUE world half a turn first. Every number comes from
 * {@link FieldPoints} and {@link ParkSpots} (game-manual field values and team spot choices) or {@code FieldConfig}.
 * Tables are built once at class load; every query is pure and allocation-free.
 */
public final class PlanField {
    private PlanField() {
    }

    public static final double M_PER_IN = FieldFrames.M_PER_IN;
    public static final double SIZE_M = FieldFrames.SIZE_M;
    public static final double HALF_M = FieldFrames.HALF_M;

    // ---------------------------------------------------------------- robot
    /** Half the footprint's diagonal (m): the keep-out inflation. */
    public static final double HALF_DIAG_M = StrictMath.hypot(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_LEFT_M);
    /** The turret axis along the robot's x (m, negative = behind the center). */
    public static final double TURRET_X_M = QbConfig.Turret.AXIS_X_M;

    // ---------------------------------------------------------------- HIVE and shots
    /** The red aim column x (m) and the two up-CELL aim points' y (audience below the pivot plane, rear above). */
    public static final double AIM_X_M = FieldConfig.HIVE_RED_CENTER_X_M;
    public static final double AIM_AUD_Y_M = HALF_M - FieldConfig.HIVE_AIM_OUT_M;
    public static final double AIM_REAR_Y_M = HALF_M + FieldConfig.HIVE_AIM_OUT_M;
    /** Shot range from the turret axis to the aim point (AUTO-PLANNER.md 5.1: 30 to 72 in) [est, shot table]. */
    public static final double SHOT_MIN_M = 30.0 * M_PER_IN;
    public static final double SHOT_MAX_M = 72.0 * M_PER_IN;
    /** The team cone about the CELL's outward axis, and the turret's hard limit (AUTO-PLANNER.md 5.1). */
    public static final double TEAM_CONE_RAD = StrictMath.toRadians(30.0);
    public static final double HARD_CONE_RAD = StrictMath.toRadians(70.0);
    /** Margin kept around the HIVE frame on top of the robot's half diagonal (m) [TUNE]. */
    public static final double HIVE_MARGIN_M = 0.0;
    /** The HIVE keep-out (m): the frame (centered on the field) grown by the half diagonal and the margin (G417). */
    public static final double HIVE_X_MIN = HALF_M - FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - HALF_DIAG_M - HIVE_MARGIN_M;
    public static final double HIVE_X_MAX = HALF_M + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + HALF_DIAG_M + HIVE_MARGIN_M;
    public static final double HIVE_Y_MIN = HALF_M - FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - HALF_DIAG_M - HIVE_MARGIN_M;
    public static final double HIVE_Y_MAX = HALF_M + FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + HALF_DIAG_M + HIVE_MARGIN_M;
    /** The HIVE frame itself (m), for the G417 referee. */
    public static final double FRAME_X_MIN = HALF_M - FieldConfig.HIVE_FRAME_WIDTH_M / 2.0;
    public static final double FRAME_X_MAX = HALF_M + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0;
    public static final double FRAME_Y_MIN = HALF_M - FieldConfig.HIVE_FRAME_DEPTH_M / 2.0;
    public static final double FRAME_Y_MAX = HALF_M + FieldConfig.HIVE_FRAME_DEPTH_M / 2.0;
    /** G402 in AUTO: the robot's center stays at or below this x (half the field less the half diagonal and 0.5 in). */
    public static final double CENTER_X_LIMIT_M = HALF_M - HALF_DIAG_M - 0.5 * M_PER_IN;

    // ---------------------------------------------------------------- shot spots
    public static final int SPOT_GL = 0;
    public static final int SPOT_S1 = 1;
    public static final int SPOT_A2 = 2;
    public static final int SPOT_LA = 3;
    public static final int SPOT_FR_DOCK = 4;
    public static final int SPOT_FR_PRE = 5;
    public static final int SPOT_R2 = 6;
    /** AW: the audience CELL off the audience wall (a Mode 2 script node; not in the planner's menu yet). */
    public static final int SPOT_AW = 7;
    public static final int SPOT_COUNT = 8;
    /** The spots the planner's menus offer: the first {@code PLANNER_SPOTS} ids (AW is for scripts only). */
    public static final int PLANNER_SPOTS = 7;
    /** "Shoot from where the robot is" (no move): the spot id a SHOOT task carries for it. */
    public static final int SPOT_HERE = -1;

    private static final String[] SPOT_NAMES = {"GL", "S1", "A2", "LA", "FRdock", "FRpre", "R2", "AW"};
    static final double[] SPOT_X = new double[SPOT_COUNT];
    static final double[] SPOT_Y = new double[SPOT_COUNT];
    static final double[] SPOT_H = new double[SPOT_COUNT];
    /** True: the spot is for the audience CELL. */
    static final boolean[] SPOT_AUD = new boolean[SPOT_COUNT];
    /** The on-the-move lane's start (LA0); the spot itself is the lane's end (LA1). */
    public static final double LA0_X;
    public static final double LA0_Y;

    // ---------------------------------------------------------------- FLOWERs, GARDEN, park
    /** Our FLOWERs in the planner: 0 the alliance-wall one, 1 the rear one (WorldView FLOWER_OUR_WALL, FLOWER_OUR_REAR). */
    public static final int OUR_FLOWERS = 2;
    static final double[] DOCK_X = new double[OUR_FLOWERS];
    static final double[] DOCK_Y = new double[OUR_FLOWERS];
    static final double[] DOCK_H = new double[OUR_FLOWERS];
    static final double[] PRE_X = new double[OUR_FLOWERS];
    static final double[] PRE_Y = new double[OUR_FLOWERS];
    public static final double[] FLOWER_AXIS_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M};
    public static final double[] FLOWER_AXIS_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M};
    /** The GARDEN wall sweep: from the GL start pose to the corner (AUTONOMY.md 6.1 item 5). */
    public static final double GARDEN_START_X;
    public static final double GARDEN_START_Y;
    public static final double GARDEN_END_X;
    public static final double GARDEN_END_Y;
    public static final double GARDEN_H;
    /** The park spots (Plow, Pmid, Phigh) at heading index 0 (heading 0, rear to the wall). */
    static final double[] PARK_X = new double[ParkSpots.COUNT];
    static final double[] PARK_Y = new double[ParkSpots.COUNT];
    static final double[] PARK_H = new double[ParkSpots.COUNT];
    /** The start pose of the record shape (GL). */
    public static final double START_X;
    public static final double START_Y;
    public static final double START_H;

    static {
        setSpot(SPOT_GL, FieldPoints.GL_START, true);
        setSpot(SPOT_S1, FieldPoints.S1, true);
        setSpot(SPOT_A2, FieldPoints.A2, true);
        setSpot(SPOT_LA, FieldPoints.LA1, true);
        setSpot(SPOT_FR_DOCK, FieldPoints.FR_DOCK, false);
        setSpot(SPOT_FR_PRE, FieldPoints.FR_PRE, false);
        setSpot(SPOT_R2, FieldPoints.R2, false);
        setSpot(SPOT_AW, FieldPoints.AW, true);
        LA0_X = FieldPoints.LA0.x * M_PER_IN;
        LA0_Y = FieldPoints.LA0.y * M_PER_IN;
        setDock(0, FieldPoints.FW_DOCK, FieldPoints.FW_PRE);
        setDock(1, FieldPoints.FR_DOCK, FieldPoints.FR_PRE);
        GARDEN_START_X = FieldPoints.GL_START.x * M_PER_IN;
        GARDEN_START_Y = FieldPoints.GL_START.y * M_PER_IN;
        GARDEN_END_X = FieldPoints.GARDEN_SWEEP_END.x * M_PER_IN;
        GARDEN_END_Y = FieldPoints.GARDEN_SWEEP_END.y * M_PER_IN;
        GARDEN_H = FieldPoints.GARDEN_SWEEP_END.heading;
        double[] p = new double[3];
        for (int i = 0; i < ParkSpots.COUNT; i++) {
            ParkSpots.pose(Alliance.RED, i, 0, p);
            PARK_X[i] = p[0];
            PARK_Y[i] = p[1];
            PARK_H[i] = p[2];
        }
        START_X = GARDEN_START_X;
        START_Y = GARDEN_START_Y;
        START_H = FieldPoints.GL_START.heading;
    }

    private static void setSpot(int i, Pose2 inches, boolean audience) {
        SPOT_X[i] = inches.x * M_PER_IN;
        SPOT_Y[i] = inches.y * M_PER_IN;
        SPOT_H[i] = inches.heading;
        SPOT_AUD[i] = audience;
    }

    private static void setDock(int f, Pose2 dock, Pose2 pre) {
        DOCK_X[f] = dock.x * M_PER_IN;
        DOCK_Y[f] = dock.y * M_PER_IN;
        DOCK_H[f] = dock.heading;
        PRE_X[f] = pre.x * M_PER_IN;
        PRE_Y[f] = pre.y * M_PER_IN;
    }

    public static String spotName(int spot) {
        return spot >= 0 && spot < SPOT_COUNT ? SPOT_NAMES[spot] : "here";
    }

    public static double spotX(int spot) {
        return SPOT_X[spot];
    }

    public static double spotY(int spot) {
        return SPOT_Y[spot];
    }

    public static double spotH(int spot) {
        return SPOT_H[spot];
    }

    public static boolean spotAudience(int spot) {
        return SPOT_AUD[spot];
    }

    /** True for the on-the-move lane spot. */
    public static boolean spotOnTheMove(int spot) {
        return spot == SPOT_LA;
    }

    public static double dockX(int f) {
        return DOCK_X[f];
    }

    public static double dockY(int f) {
        return DOCK_Y[f];
    }

    public static double dockH(int f) {
        return DOCK_H[f];
    }

    public static double preX(int f) {
        return PRE_X[f];
    }

    public static double preY(int f) {
        return PRE_Y[f];
    }

    public static double parkX(int spot) {
        return PARK_X[spot];
    }

    public static double parkY(int spot) {
        return PARK_Y[spot];
    }

    public static double parkH(int spot) {
        return PARK_H[spot];
    }

    /** The turret axis for a robot pose (writes x, y into out[0..1]). */
    public static void turret(double x, double y, double h, double[] out) {
        out[0] = x + TURRET_X_M * StrictMath.cos(h);
        out[1] = y + TURRET_X_M * StrictMath.sin(h);
    }

    /**
     * The shot quality from a robot pose at the up CELL: 1 inside the range and the team cone, 0 outside the range or the
     * hard cone, and a linear fade between the cones (the planner's hit factor). Allocation-free.
     */
    public static double shotQuality(double x, double y, double h, boolean audience) {
        double tx = x + TURRET_X_M * StrictMath.cos(h);
        double ty = y + TURRET_X_M * StrictMath.sin(h);
        double ay = audience ? AIM_AUD_Y_M : AIM_REAR_Y_M;
        double dx = AIM_X_M - tx;
        double dy = ay - ty;
        double d = StrictMath.sqrt(dx * dx + dy * dy);
        if (d < SHOT_MIN_M || d > SHOT_MAX_M) {
            return 0.0;
        }
        // the shot runs toward the CELL's outward axis: +y for the audience CELL (shot from the audience side), -y rear
        double along = audience ? dy : -dy;
        if (along <= 0.0) {
            return 0.0;
        }
        double off = StrictMath.atan2(StrictMath.abs(dx), along);
        if (off <= TEAM_CONE_RAD) {
            return 1.0;
        }
        if (off >= HARD_CONE_RAD) {
            return 0.0;
        }
        return 1.0 - (off - TEAM_CONE_RAD) / (HARD_CONE_RAD - TEAM_CONE_RAD);
    }

    /** True when a point (robot center) is inside the HIVE keep-out. */
    public static boolean inKeepOut(double x, double y) {
        return x > HIVE_X_MIN && x < HIVE_X_MAX && y > HIVE_Y_MIN && y < HIVE_Y_MAX;
    }

    /** True when a center path segment crosses the HIVE keep-out (slab test). */
    public static boolean segmentHitsKeepOut(double ax, double ay, double bx, double by) {
        return segmentHitsBox(ax, ay, bx, by, HIVE_X_MIN, HIVE_Y_MIN, HIVE_X_MAX, HIVE_Y_MAX);
    }

    /** Segment against an axis-aligned box (open interior), Liang-Barsky. */
    public static boolean segmentHitsBox(double ax, double ay, double bx, double by, double x0, double y0, double x1,
                                         double y1) {
        double t0 = 0.0;
        double t1 = 1.0;
        double dx = bx - ax;
        double dy = by - ay;
        // four clip planes, unrolled (no array)
        double pk;
        double qk;
        for (int k = 0; k < 4; k++) {
            switch (k) {
                case 0:
                    pk = -dx;
                    qk = ax - x0;
                    break;
                case 1:
                    pk = dx;
                    qk = x1 - ax;
                    break;
                case 2:
                    pk = -dy;
                    qk = ay - y0;
                    break;
                default:
                    pk = dy;
                    qk = y1 - ay;
                    break;
            }
            if (pk == 0.0) {
                if (qk <= 0.0) {
                    return false;
                }
            } else {
                double r = qk / pk;
                if (pk < 0.0) {
                    if (r > t1) {
                        return false;
                    }
                    if (r > t0) {
                        t0 = r;
                    }
                } else {
                    if (r < t0) {
                        return false;
                    }
                    if (r < t1) {
                        t1 = r;
                    }
                }
            }
        }
        return t1 - t0 > 1e-9;
    }

    /** The half-turn image of a RED pose for BLUE (or back): writes x, y, heading into out[0..2]. */
    public static void mirror(double x, double y, double h, double[] out) {
        FieldFrames.flip(x, y, h, out);
    }

    /** The robot's swept center x stays on our half in AUTO (G402). */
    public static boolean ownHalf(double x) {
        return x <= CENTER_X_LIMIT_M;
    }
}
