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
 * The Mode 2 routes as task scripts (AUTONOMY.md 12.1; AUTO-PLANNER.md 2): the fallback the drive team can pick in
 * INIT when Mode 1 is not wanted. First the scripted Queen Bee version of the three-TIP record shape (a generic name;
 * no team named) and its two re-orders (AUTO-ROUTES.md), then every {@link RouteCatalog} route converted step by
 * step. Written for RED; the director and the executor turn them for BLUE. Built once at class load;
 * {@link TaskScript#step} allocates nothing.
 */
public final class TaskScripts {
    /** The record shape: pre-loads, GARDEN wall sweep, rear CELL twice around the rear FLOWER pull, the alliance-wall
     *  FLOWER pull, the audience CELL, the partner's staged row, the audience CELL, PARK. */
    public static final String THREE_TIP_WALL_SWEEP = "three_tip_wall_sweep";
    /** The re-ordered record shape the route study recommends (AUTO-ROUTES.md 2): pre-loads in place, GARDEN sweep,
     *  rear CELL from the rear FLOWER's pre-dock, rear FLOWER pull, rear CELL from its dock (TIP 2), the partner's
     *  staged row, the audience CELL from AW, the red-wall FLOWER pull, the audience CELL from A2 (TIP 3), PARK. Every
     *  volley stops to shoot and fires every ball held (no pause rule), the 4 pre-loads included. */
    public static final String THREE_TIP_GARDEN_FIRST = "three_tip_garden_first";
    /** The user's proposed order (AUTO-ROUTES.md 2): pre-loads in place, the partner's row, rear CELL from the rear
     *  FLOWER's pre-dock, rear FLOWER pull, rear CELL from its dock (TIP 2), red-wall FLOWER pull, the audience CELL
     *  from AW, GARDEN sweep, the audience CELL from A2 (TIP 3), PARK. Volleys as in
     *  {@link #THREE_TIP_GARDEN_FIRST}. */
    public static final String THREE_TIP_PARTNER_FIRST = "three_tip_partner_first";

    private static final List<TaskScript> ALL = Collections.unmodifiableList(build());

    private TaskScripts() {
    }

    /** All scripts in INIT menu order (the record shape and its re-orders first). */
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

    /**
     * The RED start pose (inches, Pedro frame) for a script, or for Mode 1 when {@code script} is null: the record
     * shape, its re-orders, and the planner start at the GARDEN-side wall start {@link FieldPoints#GL_START}; a
     * converted catalog route at its own START pose.
     */
    public static Pose2 startPoseIn(TaskScript script) {
        if (script != null) {
            AutoRoute r = RouteCatalog.byId(script.id());
            if (r != null) {
                return r.startPose();
            }
        }
        return FieldPoints.GL_START;
    }

    private static List<TaskScript> build() {
        List<TaskScript> out = new ArrayList<>();
        Script r = new Script(THREE_TIP_WALL_SWEEP, "Three TIPs: GARDEN sweep, both FLOWERs, partner row, PARK");
        r.shoot(PlanField.SPOT_GL);
        r.add(TaskKind.COLLECT_GARDEN, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y, PlanField.GARDEN_H);
        r.shoot(PlanField.SPOT_FR_PRE);
        r.add(TaskKind.FLOWER_PULL, 1, PlanField.preX(1), PlanField.preY(1), PlanField.dockH(1));
        r.shoot(PlanField.SPOT_FR_DOCK);
        r.add(TaskKind.FLOWER_PULL, 0, PlanField.preX(0), PlanField.preY(0), PlanField.dockH(0));
        r.shoot(PlanField.SPOT_A2);
        r.add(TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN);
        r.shoot(PlanField.SPOT_A2);
        r.add(TaskKind.PARK, 1, PlanField.parkX(1), PlanField.parkY(1), PlanField.parkH(1));
        out.add(r);
        Script g = new Script(THREE_TIP_GARDEN_FIRST,
                "Three TIPs: GARDEN, rear FLOWER, partner row, wall FLOWER, PARK");
        g.shootAll(PlanField.SPOT_GL);
        g.garden();
        g.shootAll(PlanField.SPOT_FR_PRE);
        g.pull(1);
        g.shootAll(PlanField.SPOT_FR_DOCK);
        g.partnerRow();
        g.shootAll(PlanField.SPOT_AW);
        g.pull(0);
        g.shootAll(PlanField.SPOT_A2);
        g.park(ParkSpots.LOW);
        out.add(g);
        Script p = new Script(THREE_TIP_PARTNER_FIRST,
                "Three TIPs: partner row, rear FLOWER, wall FLOWER, GARDEN, PARK");
        p.shootAll(PlanField.SPOT_GL);
        p.partnerRow();
        p.shootAll(PlanField.SPOT_FR_PRE);
        p.pull(1);
        p.shootAll(PlanField.SPOT_FR_DOCK);
        p.pull(0);
        p.shootAll(PlanField.SPOT_AW);
        p.garden();
        p.shootAll(PlanField.SPOT_A2);
        p.park(ParkSpots.LOW);
        out.add(p);
        for (AutoRoute route : RouteCatalog.all()) {
            out.add(fromRoute(route));
        }
        return out;
    }

    /**
     * A {@link RouteCatalog} route as a task script: DRIVE poses become the next action's pose, INTAKE the matching
     * COLLECT, FLOWER a FLOWER_PULL of the nearest of our FLOWERs, SHOOT a SHOOT where the robot is (or at the last
     * DRIVE's pose), WAIT a YIELD, WAIT_FOR_TIP and PARK themselves; LIFT is the superstructure's own.
     */
    static TaskScript fromRoute(AutoRoute route) {
        Script s = new Script(route.id(), route.title());
        Pose2 pending = null;
        for (Step st : route.steps()) {
            switch (st.kind()) {
                case DRIVE:
                    pending = st.pose();
                    break;
                case SHOOT:
                    if (pending != null) {
                        s.add(TaskKind.SHOOT, PlanField.SPOT_HERE, m(pending.x), m(pending.y), pending.heading);
                    } else {
                        s.add(TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN);
                    }
                    pending = null;
                    break;
                case INTAKE: {
                    Pose2 p = st.pose();
                    TaskKind k = st.source() == IntakeSource.GARDEN ? TaskKind.COLLECT_GARDEN
                            : st.source() == IntakeSource.LOADING_ZONE ? TaskKind.COLLECT_LOADING_ZONE
                            : st.source() == IntakeSource.SPILL ? TaskKind.COLLECT_SPILL : TaskKind.COLLECT_SEEN;
                    if (k == TaskKind.COLLECT_GARDEN) {
                        s.add(k, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y, PlanField.GARDEN_H);
                    } else {
                        s.add(k, 0, m(p.x), m(p.y), p.heading);
                    }
                    pending = null;
                    break;
                }
                case FLOWER: {
                    Pose2 p = st.pose();
                    int f = nearestFlower(m(p.x), m(p.y));
                    s.add(TaskKind.FLOWER_PULL, f, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f));
                    pending = null;
                    break;
                }
                case WAIT:
                    s.add(TaskKind.YIELD, 0, Double.NaN, Double.NaN, Double.NaN);
                    s.last().durationS = st.seconds();
                    break;
                case WAIT_FOR_TIP:
                    s.add(TaskKind.WAIT_FOR_TIP, 0, Double.NaN, Double.NaN, Double.NaN);
                    s.last().durationS = st.seconds();
                    break;
                case PARK: {
                    Pose2 p = st.pose();
                    s.add(TaskKind.PARK, nearestPark(m(p.x), m(p.y)), m(p.x), m(p.y), p.heading);
                    pending = null;
                    break;
                }
                default:
                    break; // START (the INIT pose) and LIFT
            }
        }
        return s;
    }

    private static double m(double inches) {
        return inches * FieldFrames.M_PER_IN;
    }

    private static int nearestFlower(double x, double y) {
        int best = 0;
        double bd = Double.MAX_VALUE;
        for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
            double dx = PlanField.FLOWER_AXIS_X[f] - x;
            double dy = PlanField.FLOWER_AXIS_Y[f] - y;
            double d = dx * dx + dy * dy;
            if (d < bd) {
                bd = d;
                best = f;
            }
        }
        return best;
    }

    private static int nearestPark(double x, double y) {
        int best = 0;
        double bd = Double.MAX_VALUE;
        for (int k = 0; k < 3; k++) {
            double dx = PlanField.parkX(k) - x;
            double dy = PlanField.parkY(k) - y;
            double d = dx * dx + dy * dy;
            if (d < bd) {
                bd = d;
                best = k;
            }
        }
        return best;
    }

    /** A fixed list of task templates. */
    static final class Script implements TaskScript {
        private final String id;
        private final String title;
        private final List<Task> steps = new ArrayList<>();

        Script(String id, String title) {
            this.id = id;
            this.title = title;
        }

        void shoot(int spot) {
            add(TaskKind.SHOOT, spot, PlanField.spotX(spot), PlanField.spotY(spot), PlanField.spotH(spot));
            last().onTheMove = PlanField.spotOnTheMove(spot);
        }

        /** A stop-and-shoot volley that fires every ball held (no pause rule: the study's "fire 4"). */
        void shootAll(int spot) {
            shoot(spot);
            last().count = RuleGuards.MAX_CONTROL;
        }

        void garden() {
            add(TaskKind.COLLECT_GARDEN, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y,
                    PlanField.GARDEN_H);
        }

        void partnerRow() {
            add(TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN);
        }

        void pull(int flower) {
            add(TaskKind.FLOWER_PULL, flower, PlanField.preX(flower), PlanField.preY(flower), PlanField.dockH(flower));
        }

        void park(int spot) {
            add(TaskKind.PARK, spot, PlanField.parkX(spot), PlanField.parkY(spot), PlanField.parkH(spot));
        }

        void add(TaskKind kind, int target, double x, double y, double h) {
            Task t = new Task();
            t.kind = kind;
            t.targetId = target;
            t.xM = x;
            t.yM = y;
            t.headingRad = h;
            steps.add(t);
        }

        Task last() {
            return steps.get(steps.size() - 1);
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
