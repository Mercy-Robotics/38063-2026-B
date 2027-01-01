package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.SpillKeepOut;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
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
 * A FLOWER_PULL ends at its staging point; from there this class holds the driver's FLOWER assist for it.
 * A task blocked by a robot (see {@link #blocked}) is dropped and its target skipped, or its park spot marked blocked.
 */
public final class AutonomousTeleOp implements RequestSource {
    /** Sticks idle this long hands the drive back. */
    private static final double RESUME_IDLE_S = 1.0;
    /** Lifetime of a driver intent hint. */
    private static final double HINT_LIFE_S = 8.0;
    /** A task blocked by a robot this long is dropped and re-planned elsewhere. */
    private static final double BLOCKED_S = 2.0;

    /** Above this turn rate a frame places no ball (WorldModel). */
    private static final double LOOK_TURN_RAD_S = StrictMath.toRadians(120.0);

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
    /** A ball we could not pick up is skipped this long (s). */
    public static final double PICKUP_SKIP_S = 20.0;
    /** The drive counts as making no progress while the robot stays within this of where it was (m). */
    public static final double STUCK_M = 0.10;
    /** The avoider's speed scale under which it is holding us (crawl or stop). */
    public static final double HELD_SCALE = 0.25;
    /** A robot track this close beyond both half sides counts as contact (m). */
    public static final double CONTACT_PAD_M = 0.06;
    /** Within this of the goal beyond its tolerance, the drive has arrived (m). */
    public static final double AT_GOAL_PAD_M = 0.05;
    /** A FLOWER pull is let go after this (s) [est]. */
    public static final double PULL_LIMIT_S = 10.0;
    /** How far the shovel swings ahead of the robot's center, plus a ball (m; {@code AutoRequestSource}). */
    static final double SWEEP_REACH_M = 0.374 + 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    static final double SWEEP_SIDE_M = QbConfig.Size.EXTENT_FRONT_M + 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    /** A pickup's ball is gone with no track this close to it (m), above this confidence [est]. */
    static final double GONE_M = 0.25;
    static final double GONE_CONF = 0.15;
    /** Closer than this to our center the webcam may lose the ball under its view (m) [est]. */
    static final double BLIND_M = 0.65;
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
    /** The score spots' side when the running task started. */
    private boolean upAtStart;
    private double anchorX = Double.NaN;
    private double anchorY = Double.NaN;
    private double anchorS = Double.NaN;
    private int lastAvoidReason = AvoidResult.CLEAR;
    /** The FLOWER being pulled ({@code WorldView.FLOWER_*}), or -1. */
    private int pullFlower = -1;
    private double pullStartS;
    private boolean shovelLeft;
    private final SpillKeepOut spill = new SpillKeepOut();
    private final LookMap looks = new LookMap();
    private boolean lookUpAudience;
    private boolean lookSideKnown;
    private double lookH = Double.NaN;
    private double lookPickS;
    /** A drive turns to look only this far from its goal: the last stretch has its own heading (m). */
    static final double LOOK_FROM_M = 1.0;
    /** The look heading is chosen again after this long (s). */
    private static final double LOOK_PICK_S = 0.5;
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
        nav.keepOut(spill);
        usingRules = primary == null;
    }

    @Override
    public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        intent.askPull(pullFlower);
        intent.update(in, s, ctx, out);
        double tS = ctx.tS;
        overrideNow = false;
        boolean teleOp = in.match.phase == MatchInputs.Phase.RUNNING
                && in.match.opModeKind != MatchInputs.Kind.AUTO;
        WorldView w = world.view();
        if (teleOp) {
            reportTakenSpots(s, w, tS);
        }
        boolean spilling = spill.on();
        spill.update(tS, intent.alliance() != Alliance.BLUE, w.ourUpIsAudience(), w.midTip(), teleOp && s.shot.nextCell);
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
        if (pullFlower >= 0) {
            if (pulling(s, tS)) {
                out.sweepClearByDriver = sweepClear(s, w);
                state = State.RUNNING;
                return;
            }
            pullFlower = -1;
        }
        if (intent.assists().kind() != Assists.Kind.NONE) {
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
        rules.shotGood(s.shot.feasible && s.shot.pMake >= BasicTaskExecution.MOVE_P);
        rules.aim(w.ourUpIsAudience(), s.shot.nextCell, s.shot.feasible, tS);
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            rules.flowerChecked(f, w.flowerLastCheckS(f) > 0.0 || w.flowerLeftByAuto(f));
        }
        // The park is due: whatever runs gives way.
        if (exec.status() == TaskExecution.Status.RUNNING && exec.current().kind != TaskKind.PARK
                && rules.parkDue(s.xM, s.yM, s.headingRad, leftS)) {
            exec.abort();
            postedAtS = Double.NaN;
        }
        // A TIP happened or is due: the other CELL is next, so the score spot is on the wrong side now.
        if (exec.status() == TaskExecution.Status.RUNNING && exec.current().kind == TaskKind.SHOOT
                && (w.ourUpIsAudience() != rules.otherSide()) != upAtStart) {
            exec.abort();
            postedAtS = Double.NaN;
        }
        // the ball is gone: plan again instead of driving to where it was
        if (exec.status() == TaskExecution.Status.RUNNING && perceptionOk && isCollect(exec.current().kind)
                && ballGone(exec.current(), s, w)) {
            exec.abort();
            postedAtS = Double.NaN;
        }
        // G409: a task that ends where the balls are about to fall gives way to other work
        if (!spilling && spill.on() && exec.status() == TaskExecution.Status.RUNNING
                && exec.current().kind != TaskKind.PARK
                && spill.covers(exec.current().xM, exec.current().yM, exec.current().headingRad)) {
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
                skipTarget(cur, tS, BLOCKED_SKIP_S);
            }
            postedAtS = Double.NaN;
            clearBlocked();
        }
        if (exec.status() == TaskExecution.Status.SUCCEEDED && exec.current().kind == TaskKind.FLOWER_PULL
                && !rules.isFlowerDone(exec.current().targetId)) {
            pullFlower = exec.current().targetId;
            pullStartS = tS;
            shovelLeft = false;
            rules.flowerDone(pullFlower);
            postedAtS = Double.NaN;
            goal.clear();
            nav.reset();
            state = State.RUNNING;
            return;
        }
        if (exec.status() != TaskExecution.Status.RUNNING) {
            if (exec.status() == TaskExecution.Status.FAILED) {
                skipTarget(exec.current(), tS, RulePlanner.SKIP_S);
                if (exec.current().kind == TaskKind.SHOOT && s.fire.isBlocked(FireReason.NO_RECENT_FIX)) {
                    rules.lookFromOtherSide(tS);
                    rules.aim(w.ourUpIsAudience(), s.shot.nextCell, s.shot.feasible, tS);
                }
            }
            Horizon h = leftS <= ENDGAME_LEFT_S ? Horizon.ENDGAME : Horizon.TELEOP;
            TaskPlanner p = usingRules ? rules : primary;
            if (Double.isNaN(postedAtS)) {
                snapshot.fill(w, s, tS, h, ++snapshotSeq);
                snapshot.spill = spill;
                p.post(snapshot, h);
                postedAtS = tS;
            }
            if (p.poll(plan) && plan.valid) {
                postedAtS = Double.NaN;
                Task t = plan.first;
                if (!perceptionOk && t.kind != TaskKind.SHOOT && t.kind != TaskKind.PARK) {
                    t.kind = TaskKind.SCAN; // and hold here: blind
                    t.xM = s.xM;
                    t.yM = s.yM;
                }
                exec.start(t);
                upAtStart = w.ourUpIsAudience() != rules.otherSide();
                clearBlocked();
            } else if (!usingRules && tS - postedAtS > PLANNER_STALE_S) {
                usingRules = true;
                plannerFallbacks++;
                postedAtS = Double.NaN;
            }
            state = State.PLANNING;
        } else {
            state = State.RUNNING;
        }
        exec.tick(in, s, ctx, out, goal);
        if (Boolean.getBoolean("look")) {
            lookOnTheWay(s, w, tS);
        }
        nav.update(goal, s, w, drive.avoid(), intent.alliance() == Alliance.RED, tS, ctx.dtS);
    }

    /** On the long part of a drive, turn the body so the webcam shows what it has not seen for longest. */
    private void lookOnTheWay(RobotState s, WorldView w, double tS) {
        boolean red = intent.alliance() != Alliance.BLUE;
        if (w.frameAgeS() < WorldView.FRAME_FRESH_S && Math.abs(s.omegaRadPerS) < LOOK_TURN_RAD_S) {
            looks.see(s.xM, s.yM, s.headingRad, tS);
        }
        if (lookSideKnown && w.ourUpIsAudience() != lookUpAudience) {
            // our CELL that was up has just spilled
            double x = red ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
            double y = FieldConfig.FIELD_SIZE_M / 2.0 + (lookUpAudience ? -1.0 : 1.0) * FieldConfig.HIVE_AIM_OUT_M;
            looks.spill(x, y, SpillFallZone.RADIUS_M);
        }
        lookSideKnown = true;
        lookUpAudience = w.ourUpIsAudience();
        Task cur = exec.current();
        boolean free = cur.kind == TaskKind.SHOOT && !cur.onTheMove || isCollect(cur.kind);
        if (!free || goal.mode != DriveGoal.MODE_PATH
                || StrictMath.hypot(goal.goalXM - s.xM, goal.goalYM - s.yM) < LOOK_FROM_M) {
            lookH = Double.NaN;
            return;
        }
        if (Double.isNaN(lookH) || tS - lookPickS > LOOK_PICK_S) {
            lookH = looks.heading(s.xM, s.yM, s.headingRad, tS);
            lookPickS = tS;
        }
        goal.goalHeadingRad = lookH;
    }

    /** The FLOWER assist still has work: not refused, and the shovel has not come back in. */
    private boolean pulling(RobotState s, double tS) {
        if (intent.assists().refusal() != Assists.Refusal.NONE || tS - pullStartS > PULL_LIMIT_S) {
            return false;
        }
        // from SWEEP_IN on the robot is clear of the FLOWER, so the next task starts while the shovel stows
        boolean shovelOut = Assists.shovelOut(s.sup) && s.sup.shovel != SuperState.Shovel.SWEEP_IN;
        shovelLeft |= shovelOut;
        return shovelOut || !shovelLeft;
    }

    /** No tracked ball where the shovel swings out. */
    static boolean sweepClear(RobotState s, WorldView w) {
        if (!(w.frameAgeS() < WorldView.FRAME_FRESH_S)) {
            return false; // no ball seen without a camera is not "no ball"
        }
        double c = StrictMath.cos(s.headingRad);
        double sn = StrictMath.sin(s.headingRad);
        for (int i = 0; i < w.ballCount(); i++) {
            double dx = w.ballXM(i) - s.xM;
            double dy = w.ballYM(i) - s.yM;
            double ahead = c * dx + sn * dy;
            if (ahead > 0.0 && ahead < SWEEP_REACH_M && Math.abs(c * dy - sn * dx) < SWEEP_SIDE_M) {
                return false;
            }
        }
        return true;
    }

    /** No ball is tracked near the one this pickup drives to, and the webcam could still see it. */
    private static boolean ballGone(Task t, RobotState s, WorldView w) {
        double bx = t.xM + RulePlanner.APPROACH_M * StrictMath.cos(t.headingRad);
        double by = t.yM + RulePlanner.APPROACH_M * StrictMath.sin(t.headingRad);
        if (StrictMath.hypot(bx - s.xM, by - s.yM) < BLIND_M) {
            return false;
        }
        for (int i = 0; i < w.ballCount(); i++) {
            if (w.ballConf(i) >= GONE_CONF && StrictMath.hypot(w.ballXM(i) - bx, w.ballYM(i) - by) < GONE_M) {
                return false;
            }
        }
        return true;
    }

    /** Skips a failed task's spot, or for a pickup the ball ahead of the approach pose. */
    private void skipTarget(Task t, double tS, double durS) {
        rules.skip(t.xM, t.yM, tS, durS);
        if (isCollect(t.kind)) {
            rules.skip(t.xM + RulePlanner.APPROACH_M * StrictMath.cos(t.headingRad),
                    t.yM + RulePlanner.APPROACH_M * StrictMath.sin(t.headingRad), tS, PICKUP_SKIP_S);
        }
    }

    /** In every mode: a robot on a park spot sends the forced park to another one, or in beside the robot. */
    private void reportTakenSpots(RobotState s, WorldView w, double tS) {
        ForcedPark park = intent.forcedPark();
        if (!park.watching()) {
            return;
        }
        for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
            int robot = rules.robotOnSpot(w, intent.alliance(), spot);
            if (robot >= 0) {
                park.spotTaken(spot, w.robotXM(robot), w.robotYM(robot),
                        w.robotKind(robot) == TrackKind.OPPONENT, s, tS);
            }
        }
    }

    private void idle(State st) {
        if (exec.status() == TaskExecution.Status.RUNNING) {
            exec.abort();
        }
        pullFlower = -1;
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
        if (cur.kind != TaskKind.SHOOT && cur.kind != TaskKind.FLOWER_PULL && !parking && !isCollect(cur.kind)) {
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
