package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The static field elements perception must never read as a robot or a ball: the walls, the HIVE frame, the FLOWERs, and
 * the GARDEN and LOADING ZONE tape. Field frame, m.
 */
public final class StaticMap {
    private StaticMap() {
    }

    public static final double SIZE_M = FieldConfig.FIELD_SIZE_M;
    public static final double MID_M = SIZE_M / 2.0;
    public static final double HIVE_HALF_X_M = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0;
    public static final double HIVE_HALF_Y_M = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0;
    public static final double HIVE_LEG_M = FieldConfig.HIVE_LEG_SIZE_M;
    /** FLOWER order everywhere here: red wall, rear, blue wall, audience. */
    private static final double[] FLOWER_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    private static final double[] FLOWER_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
    /** True for a FLOWER on a side (alliance) wall, false for the rear or audience wall. */
    private static final boolean[] FLOWER_ON_SIDE_WALL = {true, false, true, false};
    private static final double FLOWER_HALF_OUT_M =
            Math.max(FieldConfig.FLOWER_AXIS_FROM_WALL_M, FieldConfig.FLOWER_TOP_OPENING_M / 2.0);
    private static final double FLOWER_HALF_ALONG_M =
            Math.max(FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / 2.0, FieldConfig.FLOWER_TOP_OPENING_M / 2.0);
    public static final int FLOWER_COUNT = 4;
    /** POLLEN slots in a FLOWER's staged column, stacked from the base plate. */
    public static final int FLOWER_SLOTS = 4;

    public static double flowerX(int f) {
        return FLOWER_X[f];
    }

    public static double flowerY(int f) {
        return FLOWER_Y[f];
    }

    public static boolean flowerOnSideWall(int f) {
        return FLOWER_ON_SIDE_WALL[f];
    }

    /** Half extent along x of FLOWER {@code f}'s base plate and pipe column. */
    public static double flowerHalfX(int f) {
        return FLOWER_ON_SIDE_WALL[f] ? FLOWER_HALF_OUT_M : FLOWER_HALF_ALONG_M;
    }

    /** Half extent along y of FLOWER {@code f}'s base plate and pipe column. */
    public static double flowerHalfY(int f) {
        return FLOWER_ON_SIDE_WALL[f] ? FLOWER_HALF_ALONG_M : FLOWER_HALF_OUT_M;
    }

    /** Height (m) of the bottom of staged slot {@code k} (0 = the bottom ball, removed first). */
    public static double flowerSlotBottomZ(int k) {
        return FieldConfig.FLOWER_BASE_PLATE_TOP_M + k * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    }

    /** True when (x, y) lies inside the field shrunk by {@code marginM} (negative: grown). */
    public static boolean insideField(double xM, double yM, double marginM) {
        double lo = FieldFrames.WALL_LOW_M + marginM;
        double hi = FieldFrames.WALL_HIGH_M - marginM;
        return xM >= lo && yM >= lo && xM <= hi && yM <= hi;
    }

    /** Distance from (x, y) to the nearest wall face (negative outside the field). */
    public static double wallDistance(double xM, double yM) {
        double d = Math.min(xM, yM) - FieldFrames.WALL_LOW_M;
        d = Math.min(d, FieldFrames.WALL_HIGH_M - xM);
        return Math.min(d, FieldFrames.WALL_HIGH_M - yM);
    }

    /** The wall nearest (x, y): 0 red (x = 0), 1 audience (y = 0), 2 blue (x = S), 3 rear (y = S). */
    public static int nearestWall(double xM, double yM) {
        int w = 0;
        double d = xM;
        if (yM < d) {
            d = yM;
            w = 1;
        }
        if (SIZE_M - xM < d) {
            d = SIZE_M - xM;
            w = 2;
        }
        if (SIZE_M - yM < d) {
            w = 3;
        }
        return w;
    }

    /** True when (x, y) lies within {@code padM} of the HIVE frame footprint (legs, foot bars, and the inside). */
    public static boolean inHiveFootprint(double xM, double yM, double padM) {
        return Math.abs(xM - MID_M) <= HIVE_HALF_X_M + padM && Math.abs(yM - MID_M) <= HIVE_HALF_Y_M + padM;
    }

    /** True when (x, y) lies within {@code padM} of one of the four HIVE legs. */
    public static boolean nearHiveLeg(double xM, double yM, double padM) {
        double lx = HIVE_HALF_X_M - HIVE_LEG_M / 2.0;
        double ly = HIVE_HALF_Y_M - HIVE_LEG_M / 2.0;
        double h = HIVE_LEG_M / 2.0 + padM;
        double ax = Math.abs(Math.abs(xM - MID_M) - lx);
        double ay = Math.abs(Math.abs(yM - MID_M) - ly);
        return ax <= h && ay <= h;
    }

    /** True when (x, y) lies within {@code padM} of the HIVE frame's base edges. */
    public static boolean nearHiveBase(double xM, double yM, double padM) {
        if (!inHiveFootprint(xM, yM, padM)) {
            return false;
        }
        double ex = HIVE_HALF_X_M - Math.abs(xM - MID_M);
        double ey = HIVE_HALF_Y_M - Math.abs(yM - MID_M);
        return Math.abs(ex) <= padM || Math.abs(ey) <= padM;
    }

    /** True when (x, y) lies within {@code padM} of a FLOWER's base plate or pipe column. */
    public static boolean nearFlower(double xM, double yM, double padM) {
        for (int f = 0; f < FLOWER_COUNT; f++) {
            if (Math.abs(xM - FLOWER_X[f]) <= flowerHalfX(f) + padM
                    && Math.abs(yM - FLOWER_Y[f]) <= flowerHalfY(f) + padM) {
                return true;
            }
        }
        return false;
    }

    /** True when (x, y) lies within {@code padM} of a GARDEN or LOADING ZONE tape edge (either alliance). */
    public static boolean nearTape(double xM, double yM, double padM) {
        for (int a = 0; a < 2; a++) {
            double x = a == 0 ? xM : SIZE_M - xM;
            double y = a == 0 ? yM : SIZE_M - yM;
            if (nearRectEdge(x, y, FieldConfig.ZONE_GARDEN_RED_X_MIN_M, FieldConfig.ZONE_GARDEN_RED_X_MAX_M,
                    FieldConfig.ZONE_GARDEN_RED_Y_MIN_M, FieldConfig.ZONE_GARDEN_RED_Y_MAX_M, padM)
                    || nearRectEdge(x, y, FieldConfig.ZONE_LOADING_RED_X_MIN_M, FieldConfig.ZONE_LOADING_RED_X_MAX_M,
                    FieldConfig.ZONE_LOADING_RED_Y_MIN_M, FieldConfig.ZONE_LOADING_RED_Y_MAX_M, padM)) {
                return true;
            }
        }
        return false;
    }

    private static boolean nearRectEdge(double x, double y, double x0, double x1, double y0, double y1, double pad) {
        if (x < x0 - pad || x > x1 + pad || y < y0 - pad || y > y1 + pad) {
            return false;
        }
        return Math.abs(x - x0) <= pad || Math.abs(x - x1) <= pad || Math.abs(y - y0) <= pad || Math.abs(y - y1) <= pad;
    }

    /**
     * True when the static field explains an obstacle seen at floor point (x, y): never robot evidence.
     */
    public static boolean explainsObstacle(double xM, double yM, double padM) {
        return wallDistance(xM, yM) <= padM || inHiveFootprint(xM, yM, padM) || nearFlower(xM, yM, padM)
                || nearTape(xM, yM, padM);
    }

    /**
     * True when a ball can be at floor point (x, y), up to {@code slackM} beyond a wall. Under the HIVE frame is allowed:
     * the spill lands there.
     */
    public static boolean ballPossible(double xM, double yM, double slackM) {
        return insideField(xM, yM, -slackM) && !nearHiveLeg(xM, yM, 0.0) && !nearFlower(xM, yM, 0.03);
    }
}
