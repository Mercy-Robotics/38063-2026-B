package org.firstinspires.ftc.teamcode.auto.routes;

import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The Mode 2 routes the drive team can pick in INIT, in menu order. RED frame; the director and the executor turn them
 * for BLUE. None has been driven on a robot [VERIFY].
 */
public final class TaskScripts {
    public static final String THREE_TIP_WALL_SWEEP = "three_tip_wall_sweep";
    public static final String THREE_TIP_GARDEN_FIRST = "three_tip_garden_first";
    public static final String THREE_TIP_PARTNER_FIRST = "three_tip_partner_first";
    public static final String TWO_TIPS_GARDEN_FLOWER_PARK = "two_tips_garden_flower_park";
    public static final String GARDEN_SHOOT_PARK = "garden_shoot_park";
    public static final String FLOWER_SHOOT_PARK = "flower_shoot_park";
    public static final String SHOOT_LEAVE_PARK = "shoot_leave_park";
    public static final String LEAVE_PARK = "leave_park";
    public static final String TWO_TIPS_REAR = "two_tips_rear";
    public static final String THREE_TIP_RECORD = "three_tip_record";

    /** Robot center to a wall its face touches (in). */
    private static final double ON_WALL_IN = FieldPoints.WALL_IN + 0.05;
    private static final Pose2 AUDIENCE_START = Pose2.ofDegrees(35.0, ON_WALL_IN, -90.0);
    private static final Pose2 AUDIENCE_SHOT = Pose2.ofDegrees(44.0, 22.0, 90.0);
    /** Partly in the LOADING ZONE, 1.5 in off the red wall. */
    private static final Pose2 WALL_PARK = Pose2.ofDegrees(ON_WALL_IN + 1.5, 103.0, 90.0);

    private static final int WALL_FLOWER = 0;
    private static final int REAR_FLOWER = 1;

    private static final List<TaskScript> ALL = Collections.unmodifiableList(build());

    private TaskScripts() {
    }

    public static List<TaskScript> all() {
        return ALL;
    }

    /** The script with this id, or null. */
    public static TaskScript byId(String id) {
        for (TaskScript s : ALL) {
            if (s.id().equals(id)) {
                return s;
            }
        }
        return null;
    }

    /** The RED start pose (inches, Pedro frame) for a script, or for the planner when {@code script} is null. */
    public static Pose2 startPoseIn(TaskScript script) {
        return script instanceof Script ? ((Script) script).start : FieldPoints.GL_START;
    }

    private static List<TaskScript> build() {
        List<TaskScript> out = new ArrayList<>();
        out.add(new Script(THREE_TIP_WALL_SWEEP, "Three TIPs: GARDEN sweep, both FLOWERs, partner row, PARK",
                FieldPoints.GL_START)
                .shoot(PlanField.SPOT_GL).garden()
                .shoot(PlanField.SPOT_FR_PRE).pull(REAR_FLOWER)
                .shoot(PlanField.SPOT_FR_DOCK).pull(WALL_FLOWER)
                .shoot(PlanField.SPOT_A2).partnerRow()
                .shoot(PlanField.SPOT_A2).park(1));
        out.add(new Script(THREE_TIP_GARDEN_FIRST, "Three TIPs: GARDEN, rear FLOWER, partner row, wall FLOWER, PARK",
                FieldPoints.GL_START)
                .shootAll(PlanField.SPOT_GL).garden()
                .shootAll(PlanField.SPOT_FR_PRE).pull(REAR_FLOWER)
                .shootAll(PlanField.SPOT_FR_DOCK).partnerRow()
                .shootAll(PlanField.SPOT_AW).pull(WALL_FLOWER)
                .shootAll(PlanField.SPOT_A2).park(ParkSpots.LOW));
        out.add(new Script(THREE_TIP_PARTNER_FIRST, "Three TIPs: partner row, rear FLOWER, wall FLOWER, GARDEN, PARK",
                FieldPoints.GL_START)
                .shootAll(PlanField.SPOT_GL).partnerRow()
                .shootAll(PlanField.SPOT_FR_PRE).pull(REAR_FLOWER)
                .shootAll(PlanField.SPOT_FR_DOCK).pull(WALL_FLOWER)
                .shootAll(PlanField.SPOT_AW).garden()
                .shootAll(PlanField.SPOT_A2).park(ParkSpots.LOW));
        out.add(new Script(TWO_TIPS_GARDEN_FLOWER_PARK, "Two TIPs: GARDEN, rear FLOWER, PARK", AUDIENCE_START)
                .shootHere().garden()
                .shootAt(FieldPoints.redRearFlowerSeat()).pull(REAR_FLOWER)
                .shootHere().wallPark());
        out.add(new Script(GARDEN_SHOOT_PARK, "GARDEN and shoot, PARK", AUDIENCE_START)
                .shootHere().garden()
                .shootAt(AUDIENCE_SHOT).wallPark());
        out.add(new Script(FLOWER_SHOOT_PARK, "Red-wall FLOWER and shoot, PARK", AUDIENCE_START)
                .shootHere().pull(WALL_FLOWER)
                .shootAt(AUDIENCE_SHOT).wallPark());
        out.add(new Script(SHOOT_LEAVE_PARK, "Shoot, LEAVE, PARK", AUDIENCE_START).shootHere().wallPark());
        out.add(new Script(LEAVE_PARK, "LEAVE and PARK only", AUDIENCE_START).wallPark());
        // all beside the rear CELL spot; the pull goes first, as the shovel refuses one after a floor pickup
        out.add(new Script(TWO_TIPS_REAR, "Two TIPs: rear FLOWER, LOADING ZONE balls twice, PARK", FieldPoints.GL_START)
                .shootAll(PlanField.SPOT_GL).pull(REAR_FLOWER)
                .shootAll(PlanField.SPOT_FR_DOCK).loadingRow()
                .shootAll(PlanField.SPOT_FR_DOCK).loadingRow()
                .shootAll(PlanField.SPOT_FR_DOCK).park(1));
        // the world record's order: the rear pull fires from its dock; the partner parks high, so low is ours. The last
        // balls are the 3 NECTAR that the first TIP dropped, beside the last shot spot: the partner's row is 3 s farther
        out.add(new Script(THREE_TIP_RECORD, "Three TIPs, record order: GARDEN, rear FLOWER, wall FLOWER, first TIP's NECTAR, PARK",
                FieldPoints.GL_START)
                .shootAll(PlanField.SPOT_GL).pull(WALL_FLOWER)
                .shootAll(PlanField.SPOT_FR_PRE).pull(REAR_FLOWER)
                .spillRow().shootAll(PlanField.SPOT_A2).facing(Lanes.SPILL_X_M, 0.46, -StrictMath.PI / 2.0).spillRow()
                .shootAll(PlanField.SPOT_A2).park(ParkSpots.LOW));
        return out;
    }

    private static final class Script implements TaskScript {
        private final String id;
        private final String title;
        private final Pose2 start;
        private final List<Task> steps = new ArrayList<>();

        Script(String id, String title, Pose2 start) {
            this.id = id;
            this.title = title;
            this.start = start;
        }

        /** The planner's volley: the pause rule may hold balls back. */
        Script shoot(int spot) {
            Task t = add(TaskKind.SHOOT, spot, PlanField.spotX(spot), PlanField.spotY(spot), PlanField.spotH(spot));
            t.onTheMove = PlanField.spotOnTheMove(spot);
            return this;
        }

        /** Fires every ball held (no pause rule). */
        Script shootAll(int spot) {
            shoot(spot);
            steps.get(steps.size() - 1).count = RuleGuards.MAX_CONTROL;
            return this;
        }

        /** The last SHOOT step's pose, for the next leg. */
        Script facing(double xM, double yM, double headingRad) {
            Task t = steps.get(steps.size() - 1);
            t.xM = xM;
            t.yM = yM;
            t.headingRad = headingRad;
            return this;
        }

        Script shootHere() {
            add(TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN);
            return this;
        }

        Script shootAt(Pose2 in) {
            add(TaskKind.SHOOT, PlanField.SPOT_HERE, in);
            return this;
        }

        Script garden() {
            add(TaskKind.COLLECT_GARDEN, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y,
                    PlanField.GARDEN_H);
            return this;
        }

        Script partnerRow() {
            add(TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN);
            return this;
        }

        Script spillRow() {
            add(TaskKind.COLLECT_LANE, Lanes.SPILL_ROW, Double.NaN, Double.NaN, Double.NaN);
            return this;
        }

        Script loadingRow() {
            add(TaskKind.COLLECT_LANE, Lanes.LOADING_ROW, Double.NaN, Double.NaN, Double.NaN);
            return this;
        }

        Script pull(int flower) {
            add(TaskKind.FLOWER_PULL, flower, PlanField.preX(flower), PlanField.preY(flower),
                    PlanField.dockH(flower));
            return this;
        }

        Script park(int spot) {
            add(TaskKind.PARK, spot, PlanField.parkX(spot), PlanField.parkY(spot), PlanField.parkH(spot));
            return this;
        }

        Script wallPark() {
            add(TaskKind.PARK, 1, WALL_PARK);
            return this;
        }

        private void add(TaskKind kind, int target, Pose2 in) {
            add(kind, target, in.x * FieldFrames.M_PER_IN, in.y * FieldFrames.M_PER_IN, in.heading);
        }

        private Task add(TaskKind kind, int target, double x, double y, double h) {
            Task t = new Task();
            t.kind = kind;
            t.targetId = target;
            t.xM = x;
            t.yM = y;
            t.headingRad = h;
            steps.add(t);
            return t;
        }

        @Override
        public String id() {
            return id;
        }

        @Override
        public String title() {
            return title;
        }

        @Override
        public int length() {
            return steps.size();
        }

        @Override
        public void step(int i, Task out) {
            out.copyFrom(steps.get(i));
        }
    }
}
