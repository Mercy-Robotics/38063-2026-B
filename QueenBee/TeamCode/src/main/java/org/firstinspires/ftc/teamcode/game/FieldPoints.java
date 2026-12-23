package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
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
    public static final double ROBOT_LENGTH_MM = QbConfig.Size.START_BOX_LENGTH_M * 1000.0;
    public static final double ROBOT_WIDTH_MM = QbConfig.Size.START_BOX_WIDTH_M * 1000.0;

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
    public static final double CONTACT_IN = ROBOT_LENGTH_MM / 2.0 / 25.4;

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
    public static final double SEAT_LEFT_IN = (ROBOT_WIDTH_MM / 2.0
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

    // ---- AUTONOMY.md 6.1 and 12.1: the record-route nodes (RED, inches; game-manual field values, team spot choices) ----

    /** Clearance kept between the robot's side and a wall it runs along (in) [TUNE]. */
    public static final double WALL_RUN_GAP_IN = 0.5;
    /** Robot center on a wall it runs along with its side (in): half the footprint plus the gap. */
    public static final double ON_WALL_IN = CONTACT_IN + WALL_RUN_GAP_IN;
    /**
     * GL start (AUTONOMY.md 12.1): left side on the audience wall just centerward of the GARDEN tape (zone.gardenRed),
     * intake facing the GARDEN row and the red wall. The pre-loads go to the audience CELL from here with no move.
     */
    public static final Pose2 GL_START = Pose2.ofDegrees(RED_GARDEN_X_MAX_IN + CONTACT_IN + WALL_RUN_GAP_IN, ON_WALL_IN,
            180.0);
    /** The GARDEN wall sweep's end: the corner, side on the audience wall (the last GARDEN ball is in the mouth). */
    public static final Pose2 GARDEN_SWEEP_END = Pose2.ofDegrees(ON_WALL_IN, ON_WALL_IN, 180.0);
    /** A2: an audience CELL shot spot inside the team cone (AUTO-PLANNER.md 5.1; heading is the next leg's). */
    public static final Pose2 A2 = Pose2.ofDegrees(44.0, 22.0, 90.0);
    /** The LA lane: shoot on the move at the audience CELL from LA0 to LA1, heading +x (AUTO-PLANNER.md 5.1). */
    public static final Pose2 LA0 = Pose2.ofDegrees(30.0, 20.0, 0.0);
    public static final Pose2 LA1 = Pose2.ofDegrees(56.0, 20.0, 0.0);
    /** S1: front on the audience wall, the first-volley spot nearest the audience CELL's axis. */
    public static final Pose2 S1 = Pose2.ofDegrees(58.75, CONTACT_IN, -90.0);
    /** R2: a rear CELL spot about 1 deg off its axis (AUTO-PLANNER.md 5.1). */
    public static final Pose2 R2 = Pose2.ofDegrees(60.0, 126.0, 90.0);
    /**
     * Docked depth from a FLOWER axis (in): half the 4 in top opening as the plate edge D [est, MEASURE on a real FLOWER]
     * plus the shield face (half the footprint): AUTO-PLANNER.md 5.1. The v2 shovel's own stop replaces it
     * [WAIT SHOVEL-SPEC-v2].
     */
    public static final double DOCK_FROM_AXIS_IN = FieldConfig.FLOWER_TOP_OPENING_M / 2.0 / FieldFrames.M_PER_IN + CONTACT_IN;
    /** The pre-dock stands 300 mm farther out than the dock (PORT-MAP.md LINE_UP) [est]. */
    public static final double PREDOCK_EXTRA_IN = 300.0 / 25.4;
    /** Red-wall FLOWER dock and pre-dock: nose in toward the red wall, centered on the FLOWER axis. */
    public static final Pose2 FW_DOCK = Pose2.ofDegrees(RED_WALL_FLOWER.x + DOCK_FROM_AXIS_IN, RED_WALL_FLOWER.y, 180.0);
    public static final Pose2 FW_PRE = Pose2.ofDegrees(FW_DOCK.x + PREDOCK_EXTRA_IN, RED_WALL_FLOWER.y, 180.0);
    /** Rear FLOWER dock and pre-dock: nose in toward the rear wall; FRdock is also a rear CELL spot (no move after a pull). */
    public static final Pose2 FR_DOCK = Pose2.ofDegrees(RED_REAR_FLOWER.x, RED_REAR_FLOWER.y - DOCK_FROM_AXIS_IN, 90.0);
    public static final Pose2 FR_PRE = Pose2.ofDegrees(RED_REAR_FLOWER.x, FR_DOCK.y - PREDOCK_EXTRA_IN, 90.0);
    /** POLLEN diameter (in): the spacing of a touching row. */
    public static final double POLLEN_DIAMETER_IN = FieldConfig.PIECE_POLLEN_DIAMETER_M / FieldFrames.M_PER_IN;
    /**
     * The partner-drop lane's default (preset P6, AUTONOMY.md 4.5): the donor's 4 pre-loads in a touching row on the tiles
     * at its audience-side face, from the red wall toward the field, rear of the red-wall FLOWER so a side-on-wall sweep
     * clears the FLOWER. The INIT answers ({@code QbTuning.Planner.P6_*}) override it.
     */
    public static final Point2 P6_ROW_FIRST = new Point2(POLLEN_DIAMETER_IN / 2.0, 76.0);
    /** The audience-wall spill row (AUTONOMY.md 6.1 item 3): where spill-1 balls rolled on the red half (x range, in). */
    public static final double SPILL_ROW_X_MIN_IN = RED_GARDEN_X_MAX_IN + 1.0;
    public static final double SPILL_ROW_X_MAX_IN = 58.0;
    /** Gap kept between the robot's side and a row of balls lying against a wall (in) [TUNE]. */
    public static final double SPILL_ROW_GAP_IN = 3.0;
    /** How far off the audience CELL's outward axis the AW stand sits (deg; inside the 30 deg team cone) [TUNE]. */
    public static final double AW_OFF_AXIS_DEG = 25.0;
    /**
     * AW (AUTO-ROUTES.md): an audience CELL stand off the audience wall, for a volley after TIP 1, when spill balls lie
     * along that wall. Its side stays one POLLEN row plus {@link #SPILL_ROW_GAP_IN} off the wall, it sits
     * {@link #AW_OFF_AXIS_DEG} off the audience CELL's outward axis on the red-wall side, and it faces the red wall, so
     * the leg to the red-wall FLOWER's pre-dock needs no turn. Game-manual field values (HIVE axis and aim point) only.
     */
    public static final Pose2 AW;

    static {
        double y = CONTACT_IN + POLLEN_DIAMETER_IN + SPILL_ROW_GAP_IN;
        double aimY = CENTER_IN - UP_CELL_OUT_IN;
        double x = RED_HIVE_AXIS_X_IN - (aimY - y) * StrictMath.tan(StrictMath.toRadians(AW_OFF_AXIS_DEG));
        AW = Pose2.ofDegrees(x, y, 180.0);
    }
}
