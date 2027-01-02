package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.world.RobotTracks;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The AUTONOMOUS TeleOp mode's request source. It runs {@link DriverIntent} first, so INIT, the rule stops, the forced
 * park, the jam holds, COLLECT, and the assists behave exactly as in AUTO_SCORE. Authority, strongest first: rule
 * stops, forced park, the driver's hard push, assist holds, autonomy. When something else has the drive, the running
 * task is aborted and planned again when control comes back.
 * With no task running, a {@link WorldSnapshot} goes to the planner; its first task runs on the {@link TaskExecution},
 * which writes this loop's asks and the {@link DriveGoal} for {@link NavDriveStep}.
 * A task blocked by a robot (see {@link #blocked}) is dropped and its target skipped, or its park spot marked blocked.
 */
public final class AutonomousTeleOp implements RequestSource {
    /** Sticks idle this long hands the drive back. */
    private static final double RESUME_IDLE_S = 1.0;
    /** Lifetime of a driver intent hint. */
    private static final double HINT_LIFE_S = 8.0;
    /** A task blocked by a robot this long is dropped and re-planned elsewhere. */
    private static final double BLOCKED_S = 2.0;

    /** For logs. Append only. */
    public enum State { OFF, DRIVER, ASSIST, FORCED_PARK, STOPPED, HOLD_LOST_TRUST, PLANNING, RUNNING }

    /** The ENDGAME horizon starts this long before the end of TeleOp (s). */
    public static final double ENDGAME_LEFT_S = 30.0;
    /** A primary planner silent this long is replaced by the rule planner for the rest of the match (s). */
    public static final double PLANNER_STALE_S = 1.0;
    /** No world frame for this long is a perception fault: only SHOOT and PARK need no fresh sighting (s). */
    public static final double PERCEPTION_STALE_S = 2.0;
    /** A blocked task's target is skipped this long (s). */
    public static final double BLOCKED_SKIP_S = 8.0;
    /** The drive counts as making no progress while the robot stays within this of where it was (m). */
    public static final double STUCK_M = 0.10;
    /** The avoider's speed scale under which it is holding us (crawl or stop). */
    public static final double HELD_SCALE = 0.25;
    /** A robot track this close beyond both half sides counts as contact (m). */
    public static final double CONTACT_PAD_M = 0.06;
    /** Within this of the goal beyond its tolerance, the drive has arrived (m). */
    public static final double AT_GOAL_PAD_M = 0.05;
    private final DriverIntent intent;
    private final TeleOpDrive drive;
    private final WorldStep world;
    private final TaskPlanner primary;
    private final RulePlanner rules;
    private final TaskExecution exec;
    private final NavDriveStep nav;
    private final DriverOverride override = new DriverOverride();
    private final IntentHints hints = new IntentHints();
    private final DriveGoal goal = new DriveGoal();
    private final WorldSnapshot snapshot = new WorldSnapshot();
    private final PlanResult plan = new PlanResult();
    private State state = State.OFF;
    private long snapshotSeq;
    private double postedAtS = Double.NaN;
    private boolean usingRules;
    private long plannerFallbacks;
    private boolean overrideNow;
    private double blockedSinceS = Double.NaN;
    private double anchorX = Double.NaN;
    private double anchorY = Double.NaN;
    private double anchorS = Double.NaN;
    private int lastAvoidReason = AvoidResult.CLEAR;
    /** {@code primary}: null for the rule planner only. */
    public AutonomousTeleOp(DriverIntent intent, TeleOpDrive drive, WorldStep world,
                            TaskPlanner primary, RulePlanner rules, TaskExecution exec, NavDriveStep nav) {
        this.intent = intent;
        this.drive = drive;
        this.world = world != null ? world : WorldStep.NONE;
        this.primary = primary;
        this.rules = rules;
        this.exec = exec;
        this.nav = nav;
        usingRules = primary == null;
    }

    @Override
    public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        WorldView w = world.view();
        if (w.worldVersion() != 0) {
            intent.assists().setOurUpIsAudience(w.ourUpIsAudience());
        }
        intent.update(in, s, ctx, out);
        double tS = ctx.tS;
        overrideNow = false;
        boolean teleOp = in.match.phase == MatchInputs.Phase.RUNNING
                && in.match.opModeKind != MatchInputs.Kind.AUTO;
        if (teleOp) {
            reportTakenSpots(s, w, tS);
        }
        if (!teleOp || intent.mode() != TeleOpMode.AUTONOMOUS) {
            idle(intent.stopped() ? State.STOPPED : State.OFF);
            return;
        }
        ForcedPark park = intent.forcedPark();
        if (intent.stopped() || park.outputsCut(tS) || out.stopAsked()) {
            idle(State.STOPPED);
            return;
        }
        if (park.active()) {
            // the avoider holds the forced park beside a robot
            park.avoiderOn(tS);
            idle(State.FORCED_PARK);
            return;
        }
        hints.update(intent.hintEvents(), tS, HINT_LIFE_S);
        Bindings.Reader r = intent.reader();
        double stick = Math.max(StrictMath.hypot(r.driveForward(), r.driveLeft()), Math.abs(r.turnCcw()));
        overrideNow = override.update(stick, ctx.dtS, TeleOpDriveMixer.HARD_PUSH, TeleOpDriveMixer.HARD_PUSH_S,
                RESUME_IDLE_S);
        if (overrideNow) {
            idle(State.DRIVER);
            return;
        }
        // also after the assist ended or was taken over: nothing else drives until its button is released
        if (intent.assists().asked()) {
            idle(State.ASSIST);
            return;
        }
        if (!s.poseValid || s.loc.trust == Trust.LOST) {
            if (exec.status() == TaskExecution.Status.RUNNING) {
                exec.abort();
            }
            goal.clear();
            goal.mode = DriveGoal.MODE_HOLD;
            nav.update(goal, s, w, drive.avoid(), intent.alliance() == Alliance.RED, tS, ctx.dtS);
            state = State.HOLD_LOST_TRUST;
            return;
        }
        double leftS = park.teleEndS() - tS;
        boolean perceptionOk = w.frameAgeS() < PERCEPTION_STALE_S || w.worldVersion() == 0;
        rules.context(intent.alliance(), leftS, hints);
        // The park is due: whatever runs gives way.
        if (exec.status() == TaskExecution.Status.RUNNING && exec.current().kind != TaskKind.PARK
                && rules.parkDue(s.xM, s.yM, s.headingRad, leftS)) {
            exec.abort();
            postedAtS = Double.NaN;
        }
        boolean drop = exec.status() == TaskExecution.Status.RUNNING && blocked(s, w, tS);
        lastAvoidReason = drive.avoid().reason;
        if (drop) {
            Task cur = exec.current();
            exec.abort();
            if (cur.kind == TaskKind.PARK) {
                rules.blockPark(parkSpotOf(cur, rules.parkSpot()), tS);
            } else {
                rules.skip(cur.xM, cur.yM, tS, BLOCKED_SKIP_S);
                if (cur.kind == TaskKind.SCAN) {
                    rules.dropLook(tS); // G421: do not go straight back
                }
                if (isCollect(cur.kind)) {
                    // A pickup's target is the ball ahead of the approach pose.
                    rules.skip(cur.xM + RulePlanner.APPROACH_M * StrictMath.cos(cur.headingRad),
                            cur.yM + RulePlanner.APPROACH_M * StrictMath.sin(cur.headingRad), tS, BLOCKED_SKIP_S);
                }
            }
            postedAtS = Double.NaN;
            clearBlocked();
        }
        if (exec.status() != TaskExecution.Status.RUNNING) {
            if (exec.status() == TaskExecution.Status.FAILED) {
                rules.skip(exec.current().xM, exec.current().yM, tS, RulePlanner.SKIP_S);
            }
            Horizon h = leftS <= ENDGAME_LEFT_S ? Horizon.ENDGAME : Horizon.TELEOP;
            TaskPlanner p = usingRules ? rules : primary;
            if (Double.isNaN(postedAtS)) {
                snapshot.fill(w, s, tS, h, ++snapshotSeq);
                p.post(snapshot, h);
                postedAtS = tS;
            }
            if (p.poll(plan) && plan.valid) {
                postedAtS = Double.NaN;
                Task t = plan.first;
                if (!perceptionOk && t.kind != TaskKind.SHOOT && t.kind != TaskKind.PARK) {
                    t.kind = TaskKind.SCAN;
                }
                Task last = exec.current();
                // a look is restarted every half second: its stall timers carry on
                boolean sameLook = t.kind == TaskKind.SCAN && last.kind == TaskKind.SCAN && t.xM == last.xM
                        && t.yM == last.yM;
                exec.start(t);
                if (!sameLook) {
                    clearBlocked();
                }
            } else if (!usingRules && tS - postedAtS > PLANNER_STALE_S) {
                usingRules = true;
                plannerFallbacks++;
                postedAtS = Double.NaN;
            }
            state = State.PLANNING;
        } else {
            state = State.RUNNING;
        }
        if (!perceptionOk && exec.current().kind == TaskKind.SCAN) {
            // never drive blind: with the webcam dead or stale a SCAN holds where the robot is
            Task cur = exec.current();
            cur.xM = s.xM;
            cur.yM = s.yM;
            cur.headingRad = s.headingRad;
        }
        exec.tick(in, s, ctx, out, goal);
        nav.update(goal, s, w, drive.avoid(), intent.alliance() == Alliance.RED, tS, ctx.dtS);
    }

    /** In every mode: a robot on a park spot sends the forced park to another one, or in beside the robot. */
    private void reportTakenSpots(RobotState s, WorldView w, double tS) {
        ForcedPark park = intent.forcedPark();
        if (!park.watching()) {
            return;
        }
        int n = Math.min(w.robotCount(), WorldView.MAX_ROBOTS);
        park.robotsAt(w, s.xM, s.yM);
        for (int r = 0; r < n; r++) {
            park.robotSeen(w.robotXM(r), w.robotYM(r), w.robotVxMps(r), w.robotVyMps(r), w, intent.alliance(), s, tS);
        }
        for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
            // every track on the spot: one skipped at the edge must not hide the next
            for (int robot = rules.robotOnSpot(w, intent.alliance(), spot, 0); robot >= 0;
                    robot = rules.robotOnSpot(w, intent.alliance(), spot, robot + 1)) {
                // a track held at the field's edge is a wall seen through a pose error
                if (!atEdge(w.robotXM(robot)) && !atEdge(w.robotYM(robot))) {
                    park.spotTaken(spot, w.robotXM(robot), w.robotYM(robot),
                            w.robotKind(robot) == TrackKind.OPPONENT, s, tS);
                }
            }
        }
    }

    private static boolean atEdge(double fieldM) {
        return fieldM <= FieldFrames.WALL_LOW_M + RobotTracks.FIELD_CLAMP_M
                || fieldM >= FieldFrames.WALL_HIGH_M - RobotTracks.FIELD_CLAMP_M;
    }

    private void idle(State st) {
        if (exec.status() == TaskExecution.Status.RUNNING) {
            exec.abort();
        }
        postedAtS = Double.NaN;
        goal.clear();
        nav.reset();
        state = st;
        clearBlocked();
        lastAvoidReason = AvoidResult.CLEAR;
    }

    private void clearBlocked() {
        blockedSinceS = Double.NaN;
        anchorS = Double.NaN;
    }

    private static boolean isCollect(TaskKind k) {
        return k == TaskKind.COLLECT_GARDEN || k == TaskKind.COLLECT_SPILL || k == TaskKind.COLLECT_SEEN
                || k == TaskKind.COLLECT_LANE || k == TaskKind.COLLECT_LOADING_ZONE;
    }

    /** The spot a PARK task drives to, or {@code fallback} when the task carries no spot. */
    static int parkSpotOf(Task t, int fallback) {
        return t.targetId >= 0 && t.targetId < ParkSpots.COUNT ? t.targetId : fallback;
    }

    /**
     * The running task should be dropped: the avoider just started a back-off, or for {@link #BLOCKED_S} a robot stood
     * on our park spot or touched us, the avoider held us short of the goal, or the drive made no progress. Uses the
     * last loop's goal and avoidance result.
     */
    private boolean blocked(RobotState s, WorldView w, double tS) {
        Task cur = exec.current();
        boolean parking = cur.kind == TaskKind.PARK;
        if (cur.kind != TaskKind.SHOOT && cur.kind != TaskKind.SCAN && !parking && !isCollect(cur.kind)) {
            return false; // the hold tasks end on their own
        }
        if (parking && StrictMath.hypot(cur.xM - s.xM, cur.yM - s.yM) <= RulePlanner.PARK_STAGE_M) {
            return false; // on the straight-in or on the spot: let the park finish
        }
        // G421: never drive straight back into a robot we just backed off from
        AvoidResult av = drive.avoid();
        if ((av.reason == AvoidResult.PIN_BACKOFF || av.reason == AvoidResult.PUSH_LIMIT)
                && lastAvoidReason != av.reason) {
            return true;
        }
        if (Double.isNaN(anchorS) || StrictMath.hypot(s.xM - anchorX, s.yM - anchorY) > STUCK_M) {
            anchorX = s.xM;
            anchorY = s.yM;
            anchorS = tS;
        }
        boolean onTheWay = (goal.mode == DriveGoal.MODE_PATH || goal.mode == DriveGoal.MODE_POSE)
                && !(StrictMath.hypot(goal.goalXM - s.xM, goal.goalYM - s.yM) <= goal.tolM + AT_GOAL_PAD_M);
        boolean still = !(StrictMath.hypot(s.vxMPerS, s.vyMPerS) >= RuleAvoider.STILL_MPS);
        boolean held = onTheWay && still && (av.reason == AvoidResult.STOP_TIME_TO_CONTACT
                || av.reason == AvoidResult.YIELD
                || av.reason == AvoidResult.SLOW_NEAR_ROBOT && av.scale < HELD_SCALE);
        if (!held && !contact(s, w) && !(parking && rules.spotTaken(w, parkSpotOf(cur, rules.parkSpot())))) {
            blockedSinceS = Double.NaN;
            return onTheWay && tS - anchorS >= BLOCKED_S;
        }
        if (Double.isNaN(blockedSinceS)) {
            blockedSinceS = tS;
        }
        return tS - blockedSinceS >= BLOCKED_S;
    }

    /** A robot's square (inscribed in its track circle) touches ours. */
    private static boolean contact(RobotState s, WorldView w) {
        int n = Math.min(w.robotCount(), WorldView.MAX_ROBOTS);
        for (int i = 0; i < n; i++) {
            if (!(w.robotConf(i) >= RuleAvoider.MIN_TRACK_CONF)) {
                continue;
            }
            double reach = w.robotRadiusM(i) / StrictMath.sqrt(2.0) + StaticKeepOuts.HALF_SIDE_M + CONTACT_PAD_M;
            if (StrictMath.hypot(w.robotXM(i) - s.xM, w.robotYM(i) - s.yM) <= reach) {
                return true;
            }
        }
        return false;
    }

    public State state() {
        return state;
    }

    /** The driver has the drive this loop. */
    public boolean overrideNow() {
        return overrideNow;
    }

    public NavDriveStep nav() {
        return nav;
    }

    public TaskExecution executor() {
        return exec;
    }

    public DriverIntent intent() {
        return intent;
    }

    public TeleOpDrive drive() {
        return drive;
    }

    public long plannerFallbacks() {
        return plannerFallbacks;
    }
}
