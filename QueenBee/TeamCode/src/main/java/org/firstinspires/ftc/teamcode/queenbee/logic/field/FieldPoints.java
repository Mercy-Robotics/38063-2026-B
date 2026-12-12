package org.firstinspires.ftc.teamcode.queenbee.logic.field;

import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;

/**
 * Field points in the Pedro frame, inches, written for RED (half turn for BLUE through {@link Alliance#fromRedX}).
 * Numbers from the team 38063 field model (logic/field/FieldModel.java, measured from the BIOBUZZ field drawings) [VERIFY].
 * The official field CAD is never shipped or modeled here.
 */
public final class FieldPoints {
    private FieldPoints() {
    }

    /** Field size used for the half turn (team FieldModel.SIZE_IN). */
    public static final double SIZE_IN = 141.348;
    public static final double CENTER_IN = SIZE_IN / 2.0;
    /** Red HIVE axis x (center - 25.5 / 2). */
    public static final double RED_HIVE_AXIS_X_IN = CENTER_IN - 25.5 / 2.0;
    /** Up CELL aim point: 16.518 in out from the axis, z 58.254 in (aim z 1479.6 mm in spec-shooter.md). */
    public static final double UP_CELL_OUT_IN = 16.518;
    public static final double AIM_Z_IN = 58.254;

    /** Red LOADING ZONE (x 0 to 11.6, y 94.6 to 117.3). */
    public static final double RED_LOADING_ZONE_X_MAX_IN = 11.573;
    public static final double RED_LOADING_ZONE_Y_MIN_IN = 94.584;
    public static final double RED_LOADING_ZONE_Y_MAX_IN = 117.274;

    /** Red GARDEN strip along the audience wall (x 0.6 to 23.3). */
    public static final double RED_GARDEN_X_MAX_IN = 23.264;

    /**
     * The up CELL aim point for an alliance. Which CELL is up is tracked from the Limelight's tags; {@code audienceSideUp} says
     * which one (placeholder until the HIVE tracker is ported).
     */
    public static Point2 upCellAim(Alliance alliance, boolean audienceSideUp) {
        double y = audienceSideUp ? CENTER_IN - UP_CELL_OUT_IN : CENTER_IN + UP_CELL_OUT_IN;
        return new Point2(RED_HIVE_AXIS_X_IN, y).fromRed(alliance, SIZE_IN);
    }

    /** The up CELL's AprilTag row: 13.104 in out from the axis (team FieldGeometry.UP_CELL_TAG_ROW_OUT_IN) [VERIFY]. */
    public static final double UP_CELL_TAG_ROW_OUT_IN = 13.104;

    /**
     * The center of the up CELL's AprilTag row (floor plan). The Limelight code uses each tag's own position from
     * {@code logic.vision.TagMap} instead.
     */
    public static Point2 upCellTagRow(Alliance alliance, boolean audienceSideUp) {
        double y = audienceSideUp ? CENTER_IN - UP_CELL_TAG_ROW_OUT_IN : CENTER_IN + UP_CELL_TAG_ROW_OUT_IN;
        return new Point2(RED_HIVE_AXIS_X_IN, y).fromRed(alliance, SIZE_IN);
    }

    /** Robot center to a wall its flat shield face touches (in): half the 452 mm square footprint. */
    public static final double CONTACT_IN = org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Robot.LENGTH_MM / 2.0
            / 25.4;

    /**
     * All four FLOWER centers in the field frame (in; team FieldGeometry FLOWER_CENTERS_IN): on the red wall, the rear wall, the
     * blue wall, and the audience wall. Both alliances' FLOWERs stand on the perimeter, so the wall sensors skip all four.
     */
    public static final double[][] FLOWER_CENTERS_IN = {
            {2.634, 47.281}, {47.281, 138.714}, {138.714, 94.067}, {94.067, 2.634}};
    /** FLOWER wall bracket length along the wall (in; team FieldGeometry). */
    public static final double FLOWER_BRACKET_ALONG_WALL_IN = 6.67;

    /** Red FLOWER centers (render/field_model.json, approximate [VERIFY]). */
    public static final Point2 RED_REAR_FLOWER = new Point2(47.281, 138.714);
    public static final Point2 RED_WALL_FLOWER = new Point2(2.634, 47.281);

    /** Fixed 86 mm seat: the FLOWER center sits 314.6 mm ahead of and 161.1 mm left of the robot center (concept-H.md 4). */
    public static final double SEAT_FORWARD_IN = 314.6 / 25.4;
    public static final double SEAT_LEFT_IN = 161.1 / 25.4;

    /** Robot seat pose for a FLOWER center and a robot heading (left side on the wall). */
    public static Pose2 flowerSeat(Point2 flowerCenter, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double x = flowerCenter.x - SEAT_FORWARD_IN * Math.cos(h) + SEAT_LEFT_IN * Math.sin(h);
        double y = flowerCenter.y - SEAT_FORWARD_IN * Math.sin(h) - SEAT_LEFT_IN * Math.cos(h);
        return new Pose2(x, y, h);
    }

    /** Red rear FLOWER seat: left side on the rear wall, facing +x. */
    public static Pose2 redRearFlowerSeat() {
        return flowerSeat(RED_REAR_FLOWER, 0.0);
    }

    /** Red-wall FLOWER seat: left side on the red wall, facing away from the audience. */
    public static Pose2 redWallFlowerSeat() {
        return flowerSeat(RED_WALL_FLOWER, 90.0);
    }
}
