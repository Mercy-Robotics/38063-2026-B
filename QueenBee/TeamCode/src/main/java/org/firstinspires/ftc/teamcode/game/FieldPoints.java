package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Point2;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Field points in the Pedro frame, inches, written for RED (half turn for BLUE through {@link Alliance#fromRedX}).
 * Every field number comes from {@link FieldConfig} (data/field.json: game-manual values; keys flagged [MEASURE] hold a
 * manual-derived default until the team measures its own field, docs/FIELD-MEASURE.md).
 */
@PortedFrom("skeleton:logic/field/FieldPoints.java")
public final class FieldPoints {
    private FieldPoints() {
    }

    /** Field size used for the half turn (team FieldModel.SIZE_IN): an alias of FieldFrames.SIZE_IN, the one home (field.json). */
    public static final double SIZE_IN = FieldFrames.SIZE_IN;
    public static final double CENTER_IN = SIZE_IN / 2.0;
    /** Red HIVE axis x (hive.redCenterX) [MEASURE]. */
    public static final double RED_HIVE_AXIS_X_IN = FieldConfig.HIVE_RED_CENTER_X_M / FieldFrames.M_PER_IN;
    /** Up CELL aim point: out from the pivot plane (hive.aimOut) and height (hive.aimZ) [MEASURE]. */
    public static final double UP_CELL_OUT_IN = FieldConfig.HIVE_AIM_OUT_M / FieldFrames.M_PER_IN;
    public static final double AIM_Z_IN = FieldConfig.HIVE_AIM_Z_M / FieldFrames.M_PER_IN;

    /** Red LOADING ZONE (zone.loadingRed) [MEASURE]. */
    public static final double RED_LOADING_ZONE_X_MAX_IN = FieldConfig.ZONE_LOADING_RED_X_MAX_M / FieldFrames.M_PER_IN;
    public static final double RED_LOADING_ZONE_Y_MIN_IN = FieldConfig.ZONE_LOADING_RED_Y_MIN_M / FieldFrames.M_PER_IN;
    public static final double RED_LOADING_ZONE_Y_MAX_IN = FieldConfig.ZONE_LOADING_RED_Y_MAX_M / FieldFrames.M_PER_IN;

    /** Red GARDEN strip along the audience wall (zone.gardenRed) [MEASURE]. */
    public static final double RED_GARDEN_X_MAX_IN = FieldConfig.ZONE_GARDEN_RED_X_MAX_M / FieldFrames.M_PER_IN;

    /**
     * The up CELL aim point for an alliance. Which CELL is up is tracked from the Limelight's tags; {@code audienceSideUp} says
     * which one (placeholder until the HIVE tracker is ported).
     */
    public static Point2 upCellAim(Alliance alliance, boolean audienceSideUp) {
        double y = audienceSideUp ? CENTER_IN - UP_CELL_OUT_IN : CENTER_IN + UP_CELL_OUT_IN;
        return new Point2(RED_HIVE_AXIS_X_IN, y).fromRed(alliance, SIZE_IN);
    }

    /** The up CELL's AprilTag row: out from the pivot plane (hive.tagRowUp) [MEASURE]. */
    public static final double UP_CELL_TAG_ROW_OUT_IN = FieldConfig.HIVE_TAG_ROW_UP_OUT_M / FieldFrames.M_PER_IN;

    /**
     * The center of the up CELL's AprilTag row (floor plan). The Limelight code uses each tag's own position from
     * {@code game.TagMap} instead.
     */
    public static Point2 upCellTagRow(Alliance alliance, boolean audienceSideUp) {
        double y = audienceSideUp ? CENTER_IN - UP_CELL_TAG_ROW_OUT_IN : CENTER_IN + UP_CELL_TAG_ROW_OUT_IN;
        return new Point2(RED_HIVE_AXIS_X_IN, y).fromRed(alliance, SIZE_IN);
    }

    /** Robot center to a wall its flat shield face touches (in): half the 452 mm square footprint. */
    public static final double CONTACT_IN = QbTuning.Robot.LENGTH_MM / 2.0 / 25.4;

    /**
     * All four FLOWER centers in the field frame (in; FieldConfig FLOWER axes) [MEASURE]: on the red wall, the rear wall,
     * the blue wall, and the audience wall. Both alliances' FLOWERs stand on the perimeter, so the wall sensors skip all
     * four.
     */
    public static final double[][] FLOWER_CENTERS_IN = {
            {FieldConfig.FLOWER_RED_WALL_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_RED_WALL_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_REAR_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_REAR_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_AUDIENCE_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M / FieldFrames.M_PER_IN}};
    /** FLOWER wall bracket length along the wall (in; flower.bracketAlongWall) [MEASURE]. */
    public static final double FLOWER_BRACKET_ALONG_WALL_IN = FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / FieldFrames.M_PER_IN;

    /** Red FLOWER centers: the rear-wall one and the red-wall one (FieldConfig FLOWER axes) [MEASURE]. */
    public static final Point2 RED_REAR_FLOWER = new Point2(FLOWER_CENTERS_IN[1][0], FLOWER_CENTERS_IN[1][1]);
    public static final Point2 RED_WALL_FLOWER = new Point2(FLOWER_CENTERS_IN[0][0], FLOWER_CENTERS_IN[0][1]);

    /**
     * Fixed 86 mm seat (concept-H.md 4): the FLOWER center sits 314.6 mm ahead of the robot center (robot geometry) and,
     * with the robot's left side on the wall's rail face, half the robot width plus field.railInset minus
     * flower.axisFromWall to its left [MEASURE].
     */
    public static final double SEAT_FORWARD_IN = 314.6 / 25.4;
    public static final double SEAT_LEFT_IN = (QbTuning.Robot.WIDTH_MM / 2.0
            + (FieldConfig.FIELD_RAIL_INSET_M - FieldConfig.FLOWER_AXIS_FROM_WALL_M) * 1000.0) / 25.4;

    /** Robot seat pose for a FLOWER center and a robot heading (left side on the wall). */
    public static Pose2 flowerSeat(Point2 flowerCenter, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double x = flowerCenter.x - SEAT_FORWARD_IN * StrictMath.cos(h) + SEAT_LEFT_IN * StrictMath.sin(h);
        double y = flowerCenter.y - SEAT_FORWARD_IN * StrictMath.sin(h) - SEAT_LEFT_IN * StrictMath.cos(h);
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
