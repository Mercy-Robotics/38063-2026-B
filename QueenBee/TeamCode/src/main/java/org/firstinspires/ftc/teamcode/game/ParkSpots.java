package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The three TeleOp park spots, each with two headings: 0 (rear to the alliance wall) and pi (front to it). Low and high
 * reach past the ends of the LOADING ZONE, and mid is centered. Written for RED and flipped for BLUE. Field frame F,
 * SI.
 */
public final class ParkSpots {
    private ParkSpots() {
    }

    public static final int LOW = 0;
    public static final int MID = 1;
    public static final int HIGH = 2;
    public static final int COUNT = 3;
    public static final int HEADINGS = 2;

    /** How far the robot's edge reaches into the zone at the low and high spots. */
    public static final double INTO_ZONE_M = 0.1651;
    /** The wall-side face's gap to the rail face. */
    public static final double WALL_GAP_M = 0.09652;

    private static final String[] NAMES = {"Plow", "Pmid", "Phigh"};

    public static String name(int spot) {
        return NAMES[spot];
    }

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

    /** The larger side extent, so both headings fit. */
    static double halfWidthAlongWall() {
        return Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M);
    }

    static double wallSideExtent(int headingIdx) {
        return headingIdx == 0 ? QbConfig.Size.EXTENT_REAR_M : QbConfig.Size.EXTENT_FRONT_M;
    }

    /** @param headingIdx 0 (heading 0 for RED) or 1 (heading pi for RED) */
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

    /** Some of the footprint of a robot centered at (x, y) is inside the zone, at any heading. */
    public static boolean partlyInZone(Alliance alliance, double x, double y) {
        double rx = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - x : x;
        double ry = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - y : y;
        double r = Math.min(Math.min(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
                Math.min(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));
        return rx - r < FieldConfig.ZONE_LOADING_RED_X_MAX_M && ry + r > FieldConfig.ZONE_LOADING_RED_Y_MIN_M
                && ry - r < FieldConfig.ZONE_LOADING_RED_Y_MAX_M;
    }

    /** How much of the footprint the fallback pose keeps inside the zone. */
    public static final double FALLBACK_OVERLAP_M = 0.10;

    /**
     * The pose when every spot is blocked: at the zone's open edge, so it never pushes into a robot that holds a spot.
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

    /** The gap to the robot in {@link #beside}: more than the camera and pose errors together (m). */
    public static final double BESIDE_GAP_M = 0.18;
    private static final double LEGAL_HALF_SIDE_M = 0.5 * 18.0 * 0.0254;

    /** A robot this near the zone's middle counts as centered: we stay on our own side of it (m). */
    public static final double CENTERED_M = 0.03;

    /**
     * The pose when an opponent at (x, y) leaves no spot free: next to it along the wall, on the side with more of the zone
     * left, or the side {@code ourY} is on when it stands in the middle. It never overlaps that robot, even where that leaves
     * us short of the zone.
     */
    public static void beside(Alliance alliance, double x, double y, double ourY, double headingRad,
                              double[] out) {
        double ry = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - y : y;
        double redHeading = alliance == Alliance.BLUE ? headingRad + Math.PI : headingRad;
        double half = halfWidthAlongWall();
        double apart = LEGAL_HALF_SIDE_M + half + BESIDE_GAP_M;
        double ours = alliance == Alliance.BLUE ? FieldFrames.SIZE_M - ourY : ourY;
        double off = ry - redY(MID);
        boolean low = Math.abs(off) > CENTERED_M ? off > 0.0 : ours < ry;
        double goalY = Math.max(FieldFrames.WALL_LOW_M + half,
                Math.min(FieldFrames.WALL_HIGH_M - half, low ? ry - apart : ry + apart));
        double goalX = FieldConfig.ZONE_LOADING_RED_X_MAX_M + QbConfig.Size.EXTENT_REAR_M - FALLBACK_OVERLAP_M;
        double psi = StrictMath.cos(redHeading) >= 0.0 ? 0.0 : Math.PI;
        if (alliance == Alliance.BLUE) {
            FieldFrames.flip(goalX, goalY, psi, out);
        } else {
            out[0] = goalX;
            out[1] = goalY;
            out[2] = psi;
        }
    }

    /** The heading of the straight-in leg: toward the alliance wall. */
    public static double approachRad(Alliance alliance) {
        return alliance == Alliance.BLUE ? 0.0 : Math.PI;
    }
}
