package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The AUTONOMOUS TeleOp mode's request source (AUTONOMY.md 9; decision AU-1): loop step 7 in place of
 * {@link DriverIntent}, which it runs first, so INIT, the rule stops, the forced park, the jam holds, COLLECT, and the
 * assist holds behave exactly as in AUTO_SCORE. Then, in the AUTONOMOUS mode only:
 * <ol>
 *   <li><b>Authority</b> (AUTONOMY.md 9): rule stops and interlocks, then the forced park, then the driver's hard push
 *   ({@link DriverOverride}), then the assist holds, then the autonomy. While any of them has the drive the autonomy
 *   gives no drive goal (its task is aborted and re-planned when control comes back).</li>
 *   <li><b>Safe states:</b> pose trust LOST (or no seeded pose) holds still; a planner that has not answered for
 *   {@link #PLANNER_STALE_S} is replaced by the rule planner (worker failure); no world frame for
 *   {@link #PERCEPTION_STALE_S} (perception fault) leaves only the tasks that need no fresh sighting (SHOOT, PARK).</li>
 *   <li><b>Plan:</b> when no task runs, a {@link WorldSnapshot} goes to the planner on the {@link Horizon#TELEOP} horizon
 *   ({@link Horizon#ENDGAME} in the last {@link #ENDGAME_LEFT_S}); its first task starts on the {@link TaskExecution}.</li>
 *   <li><b>Act:</b> the executor writes this loop's asks (source ASSIST) and the {@link DriveGoal}; the
 *   {@link NavDriveStep} turns the goal into powers that {@link TeleOpDrive} applies at step 10 through the avoidance
 *   filter.</li>
 *   <li><b>Hints:</b> gamepad 2's intent taps go to {@link IntentHints} for {@code Autonomy.HINT_LIFE_S}.</li>
 * </ol>
 * Picked in INIT only when {@code Autonomy.ENABLED} (off by default). Allocation-free per loop; bounded work.
 */
public final class AutonomousTeleOp implements RequestSource {
    /** What the autonomy is doing (logs, {@code Autonomy/State}). Code order is the log order: append only. */
    public enum State { OFF, DRIVER, ASSIST, FORCED_PARK, STOPPED, HOLD_LOST_TRUST, PLANNING, RUNNING }

    /** The endgame horizon starts this long before the end of TeleOp (s; AUTONOMY.md 6.4). */
    public static final double ENDGAME_LEFT_S = 30.0;
    /** No new pickups this long before the end: shoot what is held, then hold for the forced park (s) [est]. */
    public static final double SHOOT_BY_LEFT_S = 14.0;
    /** A primary planner silent this long is replaced by the rule planner (s). */
    public static final double PLANNER_STALE_S = 1.0;
    /** No world frame this long: perception fault (s). */
    public static final double PERCEPTION_STALE_S = 2.0;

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
    private final TuningView view;
    private final int slotResume;
    private final int slotHintLife;
    private final int slotHardPush;
    private final int slotHardPushS;
    private final int slotMargin;
    private State state = State.OFF;
    private long snapshotSeq;
    private double postedAtS = Double.NaN;
    private boolean usingRules;
    private long tasksStarted;
    private long tasksFailed;
    private long plannerFallbacks;
    private boolean overrideNow;

    /**
     * {@code primary}: lane A's planner (null: the rule planner only); {@code exec}: the task runner. Setup only.
     */
    public AutonomousTeleOp(TuningView view, DriverIntent intent, TeleOpDrive drive, WorldStep world,
                            TaskPlanner primary, RulePlanner rules, TaskExecution exec, NavDriveStep nav) {
        this.view = view;
        this.intent = intent;
        this.drive = drive;
        this.world = world != null ? world : WorldStep.NONE;
        this.primary = primary;
        this.rules = rules;
        this.exec = exec;
        this.nav = nav;
        slotResume = slot(view, "Autonomy.RESUME_IDLE_S");
        slotHintLife = slot(view, "Autonomy.HINT_LIFE_S");
        slotHardPush = slot(view, "TeleOp.HARD_PUSH");
        slotHardPushS = slot(view, "TeleOp.HARD_PUSH_S");
        slotMargin = slot(view, "Avoid.HIVE_MARGIN_M");
        usingRules = primary == null;
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** A new OpMode. */
    public void reset() {
        state = State.OFF;
        override.reset();
        hints.reset();
        goal.clear();
        nav.reset();
        exec.abort();
        rules.reset();
        postedAtS = Double.NaN;
        usingRules = primary == null;
    }

    @Override
    public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        intent.update(in, s, ctx, out);
        double tS = ctx.tS;
        overrideNow = false;
        if (in.match.phase != MatchInputs.Phase.RUNNING || in.match.opModeKind == MatchInputs.Kind.AUTO
                || intent.mode() != TeleOpMode.AUTONOMOUS) {
            idle(intent.stopped() ? State.STOPPED : State.OFF);
            return;
        }
        ForcedPark park = intent.forcedPark();
        if (intent.stopped() || park.outputsCut(tS) || out.stopAsked()) {
            idle(State.STOPPED);
            return;
        }
        if (park.active()) {
            idle(State.FORCED_PARK);
            return;
        }
        WorldView w = world.view();
        hints.update(intent.hintEvents(), tS, tuned(slotHintLife, 8.0), nearestFlower(s));
        // the driver: a hard push takes the drive in this loop; idle hands it back
        Bindings.Reader r = intent.reader();
        double stick = Math.max(StrictMath.hypot(r.driveForward(), r.driveLeft()), Math.abs(r.turnCcw()));
        boolean driver = override.update(stick, ctx.dtS, tuned(slotHardPush, 0.6), tuned(slotHardPushS, 0.15),
                tuned(slotResume, 1.0));
        if (driver) {
            overrideNow = true;
            idle(State.DRIVER);
            return;
        }
        if (intent.assists().kind() != org.firstinspires.ftc.teamcode.teleop.Assists.Kind.NONE) {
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
        rules.context(intent.alliance(), leftS, SHOOT_BY_LEFT_S, hints,
                StaticKeepOuts.hiveGrowM(tuned(slotMargin, StaticKeepOuts.DEFAULT_HIVE_MARGIN_M)));
        // the park comes due: whatever runs gives way (AUTO-PLANNER.md 12.3: leave before the forced park must)
        if (exec.status() == TaskExecution.Status.RUNNING && exec.current().kind != TaskKind.PARK
                && rules.parkDue(s.xM, s.yM, s.headingRad, leftS)) {
            exec.abort();
            postedAtS = Double.NaN;
        }
        // plan when no task runs
        if (exec.status() != TaskExecution.Status.RUNNING) {
            Task last = exec.current();
            if (exec.status() == TaskExecution.Status.FAILED) {
                tasksFailed++;
                rules.skip(last.xM, last.yM, tS);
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
                exec.start(t);
                tasksStarted++;
            } else if (!usingRules && tS - postedAtS > PLANNER_STALE_S) {
                usingRules = true; // worker failure: the rule planner from here on
                plannerFallbacks++;
                postedAtS = Double.NaN;
            }
            state = State.PLANNING;
        } else {
            state = State.RUNNING;
        }
        exec.tick(in, s, ctx, out, goal);
        nav.update(goal, s, w, drive.avoid(), intent.alliance() == Alliance.RED, tS, ctx.dtS);
    }

    /** The autonomy gives no drive goal this loop; a running task is aborted (re-planned on resume). */
    private void idle(State st) {
        if (exec.status() == TaskExecution.Status.RUNNING) {
            exec.abort();
        }
        postedAtS = Double.NaN;
        goal.clear();
        nav.reset();
        state = st;
    }

    /** The FLOWER (world index: 0 our wall, 1 our rear, 2 their wall, 3 their rear) nearest the robot. */
    private int nearestFlower(RobotState s) {
        int best = -1;
        double bestD = Double.POSITIVE_INFINITY;
        boolean red = intent.alliance() == Alliance.RED;
        for (int f = 0; f < StaticKeepOuts.FLOWERS; f++) {
            double d = StrictMath.hypot(StaticKeepOuts.flowerX(f) - s.xM, StaticKeepOuts.flowerY(f) - s.yM);
            if (d < bestD) {
                bestD = d;
                best = f;
            }
        }
        // StaticKeepOuts numbers the FLOWERs 0 red wall, 1 rear, 2 blue wall, 3 audience; the world numbers them ours first
        if (best < 0) {
            return -1;
        }
        int ourWall = red ? 0 : 2;
        int ourRear = red ? 1 : 3;
        int theirWall = red ? 2 : 0;
        return best == ourWall ? 0 : best == ourRear ? 1 : best == theirWall ? 2 : 3;
    }

    // ------------------------------------------------------------------------------------------------ views

    public State state() {
        return state;
    }

    /** The driver took the drive this loop (a hard push or a steady one). */
    public boolean overrideNow() {
        return overrideNow;
    }

    public DriverOverride override() {
        return override;
    }

    public IntentHints hints() {
        return hints;
    }

    public DriveGoal goal() {
        return goal;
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

    public long tasksStarted() {
        return tasksStarted;
    }

    public long tasksFailed() {
        return tasksFailed;
    }

    public long plannerFallbacks() {
        return plannerFallbacks;
    }

    /** The rule planner is answering (no primary, or the primary went stale). */
    public boolean usingRules() {
        return usingRules;
    }
}
