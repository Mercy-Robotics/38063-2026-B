package org.firstinspires.ftc.teamcode.auto.routes;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Every Queen Bee AUTO route as data, written once for RED ({@link AutoRoute#forAlliance} gives BLUE), in the Driver Station menu
 * order. Same structure as the team 38063 RouteCatalog. ALL ROUTES ARE PLACEHOLDERS: poses come from proposal/autos-draft.json
 * (routine R1) and the game-manual field values ({@code FieldConfig}, data/field.json) and have not been driven. They are
 * named for the AUTO tasks: two HIVE tips, GARDEN
 * clearing (corner POLLEN included), FLOWER depollinating, LEAVE, and PARK.
 * To add one: write it below and add it to {@link #build()} in menu order.
 */
@PortedFrom(value = "skeleton:logic/auto/RouteCatalog.java", retireIn = "M6")
public final class RouteCatalog {
    /** AUTO GARDEN aims this far into both walls. */
    private static final double GARDEN_PUSH_IN = 3.0;

    public static final String TWO_TIPS_GARDEN_FLOWER_PARK = "two_tips_garden_flower_park";
    public static final String GARDEN_SHOOT_PARK = "garden_shoot_park";
    public static final String FLOWER_SHOOT_PARK = "flower_shoot_park";
    public static final String SHOOT_LEAVE_PARK = "shoot_leave_park";
    public static final String LEAVE_PARK = "leave_park";

    /** Robot center to a wall its face touches (in). */
    private static final double ON_WALL_IN = FieldPoints.ROBOT_LENGTH_MM / 2.0 / 25.4 + 0.05;

    /** Start: front on the audience wall at x 35 (R1), facing the audience; volley 1 from here. */
    static final Pose2 AUDIENCE_START = Pose2.ofDegrees(35.0, ON_WALL_IN, -90.0);
    /**
     * GARDEN corner (proposal/autos-draft.json R1, decision 15): H's square-on approach, left side on the audience wall, front on
     * the red wall, facing the red wall (heading 180). The contact re-anchor ({@code localization.ContactAnchors}) sets x, y, and
     * heading here.
     */
    static final Pose2 GARDEN_CORNER = Pose2.ofDegrees(ON_WALL_IN, ON_WALL_IN, 180.0);
    /**
     * The GARDEN intake step's target: {@code GARDEN_PUSH_IN} past the corner into both walls, so the drive keeps pushing
     * forward and left into the corner (the drive stall seats it, autos-draft) and the contact re-anchor can fire.
     */
    static final Pose2 GARDEN_CORNER_PUSH = Pose2.ofDegrees(ON_WALL_IN - GARDEN_PUSH_IN,
            ON_WALL_IN - GARDEN_PUSH_IN, 180.0);
    /** GARDEN line-up (autos-draft R1): left side on the audience wall at x 21, facing the red wall. */
    static final Pose2 GARDEN_LINEUP = Pose2.ofDegrees(21.0, ON_WALL_IN, 180.0);
    /** A shooting spot on the audience side (R1 volley 4 spot). */
    static final Pose2 AUDIENCE_SHOT = Pose2.ofDegrees(44.0, 22.0, 90.0);
    /** Up the alliance lane, short of the rear FLOWER seat. */
    static final Pose2 LANE_UP = Pose2.ofDegrees(24.0, 118.0, 0.0);
    /** PARK: partly in the LOADING ZONE, 1.5 in off the red wall (R1). */
    static final Pose2 PARK = Pose2.ofDegrees(ON_WALL_IN + 1.5, 103.0, 90.0);
    /** LEAVE: off the start line toward the HIVE side. */
    static final Pose2 LEAVE = Pose2.ofDegrees(35.0, 26.0, -90.0);

    private static final List<AutoRoute> ALL = Collections.unmodifiableList(build());

    private RouteCatalog() {
    }

    /** All routes, RED frame, in menu order. */
    public static List<AutoRoute> all() {
        return ALL;
    }

    /** The route with this id, or null. */
    public static AutoRoute byId(String id) {
        for (AutoRoute r : ALL) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        return null;
    }

    private static List<AutoRoute> build() {
        List<AutoRoute> out = new ArrayList<>();
        Pose2 rearSeat = FieldPoints.redRearFlowerSeat();
        Pose2 wallSeat = FieldPoints.redWallFlowerSeat();

        out.add(AutoRoute.builder(TWO_TIPS_GARDEN_FLOWER_PARK)
                .title("Two TIPs: GARDEN, rear FLOWER, PARK")
                .description("R1 core: volley 1 (4 pre-loads) tips the up CELL; sweep the GARDEN with the corner POLLEN; lift up; "
                        + "rear FLOWER seat: volley 2, pull 4 POLLEN, volley 3 for TIP 2; PARK in the LOADING ZONE.")
                .step(Step.start(AUDIENCE_START, "front on the audience wall, 4 pre-loads"))
                .step(Step.shootTip(2.0, 3, "volley 1: 4 pre-loads (TIP 1 on ball 3)"))
                .step(Step.drive(GARDEN_LINEUP, 0.6, "onto the audience wall, left side on it, facing the red wall"))
                .step(Step.intake(IntakeSource.GARDEN, GARDEN_CORNER_PUSH, 4, 2.5, "GARDEN, corner POLLEN included"))
                .step(Step.lift(true, "lift up while still"))
                .step(Step.drive(LANE_UP, 0.8, "up the alliance lane"))
                .step(Step.drive(rearSeat, 0.4, "to the rear FLOWER seat"))
                .step(Step.shoot(2.0, "volley 2 from the seat"))
                .step(Step.flower(rearSeat, 4, 5.5, "rear FLOWER: pull 4 POLLEN"))
                .step(Step.shootTip(2.0, 4, "volley 3 from the seat (TIP 2 on ball 4 [VERIFY])"))
                .step(Step.lift(false, "lift down before PARK"))
                .step(Step.park(PARK, "PARK: partly in the LOADING ZONE"))
                .build());

        out.add(AutoRoute.builder(GARDEN_SHOOT_PARK)
                .title("GARDEN and shoot, PARK")
                .description("Volley 1; GARDEN with the corner POLLEN; volley 2 from the audience side; PARK.")
                .step(Step.start(AUDIENCE_START, "front on the audience wall, 4 pre-loads"))
                .step(Step.shootTip(2.0, 3, "volley 1: 4 pre-loads (TIP 1 on ball 3)"))
                .step(Step.drive(GARDEN_LINEUP, 0.6, "onto the audience wall, left side on it, facing the red wall"))
                .step(Step.intake(IntakeSource.GARDEN, GARDEN_CORNER_PUSH, 4, 2.5, "GARDEN, corner POLLEN included"))
                .step(Step.drive(AUDIENCE_SHOT, 0.8, "out to shooting range"))
                .step(Step.shoot(2.0, "volley 2"))
                .step(Step.park(PARK, "PARK"))
                .build());

        out.add(AutoRoute.builder(FLOWER_SHOOT_PARK)
                .title("Red-wall FLOWER and shoot, PARK")
                .description("Volley 1; red-wall FLOWER: pull 4 POLLEN; volley 2; PARK.")
                .step(Step.start(AUDIENCE_START, "front on the audience wall, 4 pre-loads"))
                .step(Step.shootTip(2.0, 3, "volley 1: 4 pre-loads (TIP 1 on ball 3)"))
                .step(Step.drive(Pose2.ofDegrees(wallSeat.x + 2.0, wallSeat.y - 8.0, 90.0), 0.6, "line up below the FLOWER"))
                .step(Step.flower(wallSeat, 4, 5.5, "red-wall FLOWER: pull 4 POLLEN"))
                .step(Step.drive(AUDIENCE_SHOT, 0.8, "to shooting range"))
                .step(Step.shoot(2.0, "volley 2"))
                .step(Step.park(PARK, "PARK"))
                .build());

        out.add(AutoRoute.builder(SHOOT_LEAVE_PARK)
                .title("Shoot, LEAVE, PARK")
                .description("Volley 1 from the start, then LEAVE and PARK.")
                .step(Step.start(AUDIENCE_START, "front on the audience wall, 4 pre-loads"))
                .step(Step.shootTip(2.0, 3, "volley 1: 4 pre-loads (TIP 1 on ball 3)"))
                .step(Step.drive(LEAVE, 0.6, "LEAVE"))
                .step(Step.park(PARK, "PARK"))
                .build());

        out.add(AutoRoute.builder(LEAVE_PARK)
                .title("LEAVE and PARK only")
                .description("No shooter: LEAVE the start line and PARK in the LOADING ZONE.")
                .step(Step.start(AUDIENCE_START, "front on the audience wall"))
                .step(Step.drive(LEAVE, 0.6, "LEAVE"))
                .step(Step.park(PARK, "PARK"))
                .build());
        return out;
    }
}
