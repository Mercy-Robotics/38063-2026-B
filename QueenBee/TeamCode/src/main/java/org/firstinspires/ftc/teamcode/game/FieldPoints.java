package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.Point2;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Field points in the Pedro frame, inches and degrees, written for RED. The FieldConfig numbers come from the game
 * manual; MEASURE them on the team's own field.
 */
public final class FieldPoints {
    public static final double ROBOT_LENGTH_MM = QbConfig.Size.START_BOX_LENGTH_M * 1000.0;
    public static final double ROBOT_WIDTH_MM = QbConfig.Size.START_BOX_WIDTH_M * 1000.0;

    private FieldPoints() {
    }

    public static final double SIZE_IN = FieldFrames.SIZE_IN;
    public static final double CENTER_IN = SIZE_IN / 2.0;
    public static final double RED_HIVE_AXIS_X_IN = FieldConfig.HIVE_RED_CENTER_X_M / FieldFrames.M_PER_IN;
    public static final double UP_CELL_OUT_IN = FieldConfig.HIVE_AIM_OUT_M / FieldFrames.M_PER_IN;
    public static final double RED_GARDEN_X_MAX_IN = FieldConfig.ZONE_GARDEN_RED_X_MAX_M / FieldFrames.M_PER_IN;

    public static final double CONTACT_IN = ROBOT_LENGTH_MM / 2.0 / 25.4;

    /** Red wall, rear wall, blue wall, audience wall. Both alliances' FLOWERs stand on the perimeter. */
    public static final double[][] FLOWER_CENTERS_IN = {
            {FieldConfig.FLOWER_RED_WALL_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_RED_WALL_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_REAR_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_REAR_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M / FieldFrames.M_PER_IN},
            {FieldConfig.FLOWER_AUDIENCE_AXIS_X_M / FieldFrames.M_PER_IN,
                    FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M / FieldFrames.M_PER_IN}};
    public static final Point2 RED_REAR_FLOWER = new Point2(FLOWER_CENTERS_IN[1][0], FLOWER_CENTERS_IN[1][1]);
    public static final Point2 RED_WALL_FLOWER = new Point2(FLOWER_CENTERS_IN[0][0], FLOWER_CENTERS_IN[0][1]);

    /** The FLOWER center seen from a robot in its seat, with the robot's left side on the wall's rail face. */
    public static final double SEAT_FORWARD_IN = 314.6 / 25.4;
    public static final double SEAT_LEFT_IN = (ROBOT_WIDTH_MM / 2.0
            + (FieldConfig.FIELD_RAIL_INSET_M - FieldConfig.FLOWER_RED_WALL_AXIS_X_M) * 1000.0) / 25.4;

    /** The seat pose for a FLOWER center and a robot heading. */
    public static Pose2 flowerSeat(Point2 flowerCenter, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double x = flowerCenter.x - SEAT_FORWARD_IN * StrictMath.cos(h) + SEAT_LEFT_IN * StrictMath.sin(h);
        double y = flowerCenter.y - SEAT_FORWARD_IN * StrictMath.sin(h) - SEAT_LEFT_IN * StrictMath.cos(h);
        return new Pose2(x, y, h);
    }

    public static Pose2 redRearFlowerSeat() {
        return flowerSeat(RED_REAR_FLOWER, 0.0);
    }

    /** Clearance between the robot's side and a wall it runs along. */
    public static final double WALL_RUN_GAP_IN = 0.5;
    /** The robot center with an end or side on a wall's inside face. */
    public static final double WALL_IN = CONTACT_IN + FieldConfig.FIELD_RAIL_INSET_M / FieldFrames.M_PER_IN;
    public static final double ON_WALL_IN = WALL_IN + WALL_RUN_GAP_IN;
    /**
     * GL start: left side on the audience wall next to the GARDEN tape, intake toward the red wall. The pre-loads go to
     * the audience CELL with no move.
     */
    public static final Pose2 GL_START = Pose2.ofDegrees(RED_GARDEN_X_MAX_IN + CONTACT_IN + WALL_RUN_GAP_IN, ON_WALL_IN,
            180.0);
    /** The end of the GARDEN wall sweep: the corner, with the last ball in the mouth. */
    public static final Pose2 GARDEN_SWEEP_END = Pose2.ofDegrees(ON_WALL_IN, ON_WALL_IN, 180.0);
    /** An audience CELL shot spot; the heading is the next leg's. */
    public static final Pose2 A2 = Pose2.ofDegrees(44.0, 22.0, 90.0);
    /** The lane for shooting on the move at the audience CELL. */
    public static final Pose2 LA0 = Pose2.ofDegrees(30.0, 20.0, 0.0);
    public static final Pose2 LA1 = Pose2.ofDegrees(56.0, 20.0, 0.0);
    /** Front on the audience wall: the first-volley spot nearest the audience CELL's axis. */
    public static final Pose2 S1 = Pose2.ofDegrees(58.75, WALL_IN, -90.0);
    /** A rear CELL spot about 1 deg off its axis. */
    public static final Pose2 R2 = Pose2.ofDegrees(60.0, 126.0, 90.0);
    /**
     * Docked depth from a FLOWER axis: half its top opening plus half the footprint (est, MEASURE on a real FLOWER).
     */
    public static final double DOCK_FROM_AXIS_IN = (FieldConfig.FLOWER_RING_RADIUS_M + 0.002) / FieldFrames.M_PER_IN + CONTACT_IN;
    /** The pre-dock is this much farther out (est). */
    public static final double PREDOCK_EXTRA_IN = 300.0 / 25.4;
    /** Nose in toward the wall, centered on the FLOWER axis. */
    public static final Pose2 FW_DOCK = Pose2.ofDegrees(RED_WALL_FLOWER.x + DOCK_FROM_AXIS_IN, RED_WALL_FLOWER.y, 180.0);
    public static final Pose2 FW_PRE = Pose2.ofDegrees(FW_DOCK.x + PREDOCK_EXTRA_IN, RED_WALL_FLOWER.y, 180.0);
    /** Also a rear CELL spot, so a pull needs no move before its shots. */
    public static final Pose2 FR_DOCK = Pose2.ofDegrees(RED_REAR_FLOWER.x, RED_REAR_FLOWER.y - DOCK_FROM_AXIS_IN, 90.0);
    public static final Pose2 FR_PRE = Pose2.ofDegrees(RED_REAR_FLOWER.x, FR_DOCK.y - PREDOCK_EXTRA_IN, 90.0);
    /**
     * Shots just before a rear pull, 190 mm short of the dock: past the 30 in minimum range (the pre-dock is not), with
     * the shovel at INSERT still short of the FLOWER's opening.
     */
    public static final Pose2 FR_BANK = Pose2.ofDegrees(RED_REAR_FLOWER.x, FR_DOCK.y - 190.0 / 25.4, 90.0);
    public static final double POLLEN_DIAMETER_IN = FieldConfig.PIECE_POLLEN_DIAMETER_M / FieldFrames.M_PER_IN;
    /** Gap between the robot's side and a row of balls lying against a wall. */
    public static final double SPILL_ROW_GAP_IN = 3.0;
    /** Degrees off the audience CELL's outward axis, inside the 30 deg team cone. */
    public static final double AW_OFF_AXIS_DEG = 25.0;
    /**
     * An audience CELL stand off the audience wall, for when spilled balls lie along it. It faces the red wall, so the
     * leg to that FLOWER needs no turn.
     */
    public static final Pose2 AW;

    static {
        double y = WALL_IN + POLLEN_DIAMETER_IN + SPILL_ROW_GAP_IN;
        double aimY = CENTER_IN - UP_CELL_OUT_IN;
        double x = RED_HIVE_AXIS_X_IN - (aimY - y) * StrictMath.tan(StrictMath.toRadians(AW_OFF_AXIS_DEG));
        AW = Pose2.ofDegrees(x, y, 180.0);
    }
}
