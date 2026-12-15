package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The three TeleOp park spots Plow, Pmid, and Phigh (AUTO-PLANNER.md 5.1; M5-PLAN.md G13), each with two headings:
 * derived from the {@code FieldConfig} LOADING ZONE keys ({@code zone.loadingRed}, Competition Manual TU13 9.3 and
 * EFG 8.3 [MEASURE]), the rail inset ({@code field.railInset} [MEASURE]), and the robot's extents
 * ({@code QbConfig.Size}), written for RED and turned half a turn for BLUE ({@link FieldFrames#flip}). No new field key.
 * <p>
 * Along the wall: Plow and Phigh put the robot's edge {@link #INTO_ZONE_M} past each end of the zone, Pmid is centered.
 * Across: the wall-side face stands {@link #WALL_GAP_M} off the rail face, which keeps the 2.50 in park clearance of
 * AUTO-PLANNER.md 12.2 and leaves more than 7 in of the footprint inside the 11 in deep zone. Heading 0 faces away from
 * the alliance wall (the rear on the wall side); heading pi faces the wall (the front on the wall side). Field frame F,
 * meters and radians. Pure, allocation-free (results go into caller arrays).
 */
public final class ParkSpots {
    private ParkSpots() {
    }

    /** Plow, Pmid, Phigh. */
    public static final int LOW = 0;
    public static final int MID = 1;
    public static final int HIGH = 2;
    public static final int COUNT = 3;
    /** Headings per spot: 0 (away from the wall) and pi (facing it). */
    public static final int HEADINGS = 2;

    /** How far the robot's edge reaches past each end of the zone at Plow and Phigh (6.5 in; AUTO-PLANNER.md 5.1) [TUNE]. */
    public static final double INTO_ZONE_M = 0.1651;
    /** The wall-side face's gap to the rail face (3.8 in; AUTO-PLANNER.md 5.1) [TUNE]. */
    public static final double WALL_GAP_M = 0.09652;

    private static final String[] NAMES = {"Plow", "Pmid", "Phigh"};

    /** "Plow", "Pmid", "Phigh". */
    public static String name(int spot) {
        return NAMES[spot];
    }

    /** The spot's center y along the alliance wall (RED, m). */
    static double redY(int spot) {
        double yMin = FieldConfig.ZONE_LOADING_RED_Y_MIN_M;
        double yMax = FieldConfig.ZONE_LOADING_RED_Y_MAX_M;
        double half = halfWidthAlongWall();
        switch (spot) {
            case LOW:
                return yMin + INTO_ZONE_M - half;
            case HIGH:
                return yMax - INTO_ZONE_M + half;
            default:
                return 0.5 * (yMin + yMax);
        }
    }

    /** Half the footprint along the wall (the larger side extent, so both headings fit). */
    static double halfWidthAlongWall() {
        return Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M);
    }

    /** The extent toward the wall for a heading index (0: the rear, 1: the front). */
    static double wallSideExtent(int headingIdx) {
        return headingIdx == 0 ? QbConfig.Size.EXTENT_REAR_M : QbConfig.Size.EXTENT_FRONT_M;
    }

    /**
     * The pose of a spot (F, m, m, rad) for an alliance.
     *
     * @param spot       {@link #LOW}, {@link #MID}, or {@link #HIGH}
     * @param headingIdx 0 (heading 0 for RED) or 1 (heading pi for RED)
     * @param out        length 3 or more
     */
    public static void pose(Alliance alliance, int spot, int headingIdx, double[] out) {
        double x = FieldConfig.FIELD_RAIL_INSET_M + WALL_GAP_M + wallSideExtent(headingIdx);
        double y = redY(spot);
        double psi = headingIdx == 0 ? 0.0 : Math.PI;
        if (alliance == Alliance.BLUE) {
            FieldFrames.flip(x, y, psi, out);
        } else {
            out[0] = x;
            out[1] = y;
            out[2] = psi;
        }
    }

    /** True when a robot center at (x, y) has some of its footprint inside the alliance's LOADING ZONE (any heading). */
    public static boolean partlyInZone(Alliance alliance, double x, double y) {
        double rx = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - x : x;
        double ry = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - y : y;
        double r = Math.min(Math.min(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
                Math.min(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
        return rx - r < FieldConfig.ZONE_LOADING_RED_X_MAX_M && ry + r > FieldConfig.ZONE_LOADING_RED_Y_MIN_M
                && ry - r < FieldConfig.ZONE_LOADING_RED_Y_MAX_M;
    }

    /** How much of the footprint the fallback pose keeps inside the zone (m) [TUNE]. */
    public static final double FALLBACK_OVERLAP_M = 0.10;

    /**
     * The pose when every spot is blocked (AUTO-PLANNER.md 12.3 RETARGET "no free spot left"; the M7
     * {@code ParkSpotSearch} replaces it): the zone's middle along the wall, heading 0, with only
     * {@link #FALLBACK_OVERLAP_M} of the footprint's rear inside the zone, so the robot stops at the zone's open edge
     * rather than pushing into a robot that holds the spots.
     */
    public static void fallback(Alliance alliance, double[] out) {
        double x = FieldConfig.ZONE_LOADING_RED_X_MAX_M + QbConfig.Size.EXTENT_REAR_M - FALLBACK_OVERLAP_M;
        double y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        if (alliance == Alliance.BLUE) {
            FieldFrames.flip(x, y, 0.0, out);
        } else {
            out[0] = x;
            out[1] = y;
            out[2] = 0.0;
        }
    }

    /** The heading of the straight-in leg into a spot (F, rad): toward the alliance wall. */
    public static double approachRad(Alliance alliance) {
        return alliance == Alliance.BLUE ? 0.0 : Math.PI;
    }

    /** The zone's center (F, m) for an alliance, into {@code out[0..1]}. */
    public static void zoneCenter(Alliance alliance, double[] out) {
        double x = 0.5 * (FieldConfig.ZONE_LOADING_RED_X_MIN_M + FieldConfig.ZONE_LOADING_RED_X_MAX_M);
        double y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        out[0] = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - x : x;
        out[1] = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - y : y;
    }
}
