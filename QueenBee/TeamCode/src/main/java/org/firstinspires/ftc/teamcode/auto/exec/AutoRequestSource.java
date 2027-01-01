package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.world.WorldView;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.ParkGuard;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.EdgeButton;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.world.WorldStep;

import java.util.List;

/**
 * The AUTO request source: each loop it snapshots the world (RED frame), lets the {@link AutoDirector} pick the task
 * (Mode 1: the planner; Mode 2: a {@link TaskScript}), and ticks the {@link TaskExecutor}. In INIT, gamepad 1 D-pad up
 * and down pick the mode while the planner plans from the start snapshot, and RS held 1 s confirms the zeros and the
 * pre-loads: the robot never does that by itself. The planner config is re-read only in INIT.
 * Allocation-free per loop.
 */
public final class AutoRequestSource implements RequestSource {
    /** Everything IDLE from here (s of AUTO). */
    public static final double STOP_ALL_S = 29.7;
    /** The drain must fit this long before the park guard (s). */
    public static final double DRAIN_FIT_S = 2.0;
    /** Gamepad 1 RS held this long in INIT confirms the zeros and the 4 pre-loads (s), as in TeleOp. */
    public static final double CONFIRM_HOLD_S = 1.0;

    private final WorldStep world;
    private final AutoDirector director;
    private final TaskExecutor exec;
    private final DriveGoal goal;
    private final Superstructure superstructure;
    private final AutoDriveStep drive;
    private final KineticPort kinetic;
    private final TuningView view;
    private final List<TaskScript> scripts;
    private final WorldSnapshot snap = new WorldSnapshot();
    private final Task next = new Task();
    private final AutoLog log = new AutoLog();
    private final AutoLog.TaskStatus taskLog = new AutoLog.TaskStatus();

    private int choice;
    /** Robot center to the shovel's farthest reach in its swing (m), from CAD. */
    private static final double SWEEP_REACH_M = 0.374;
    private static final double BALL_R_M = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    private int appliedChoice = -1;
    private int lastButtons;
    private double confirmFromS = Double.NaN;
    private int tuningSeen = -1;
    /** True at first: a trigger already down is not a press. */
    private final EdgeButton flowerKey = new EdgeButton();
    private boolean flowerKeyUsed;
    private long seq;
    private boolean started;
    private double startTS;
    private double matchT;
    private boolean taskOpen;
    private int tasksStarted;

    /** {@code superstructure} (its dock facts) and {@code drive} (its dock controller) may be null. */
    public AutoRequestSource(WorldStep world, AutoDirector director, TaskExecutor exec, DriveGoal goal,
                             Superstructure superstructure, AutoDriveStep drive, KineticPort kinetic, TuningView view) {
        this.world = world;
        this.director = director;
        this.exec = exec;
        this.goal = goal;
        this.superstructure = superstructure;
        this.drive = drive;
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        this.view = view;
        this.scripts = TaskScripts.all();
    }

    /** 0 = Mode 1 (the planner), k = Mode 2 script {@code k - 1}. */
    public int choices() {
        return scripts.size() + 1;
    }

    public int choice() {
        return choice;
    }

    public void setChoice(int c) {
        choice = Math.max(0, Math.min(choices() - 1, c));
    }

    /** The script of the current choice, or null for Mode 1. */
    public TaskScript choiceScript() {
        return choice == 0 ? null : scripts.get(choice - 1);
    }

    /** For INIT telemetry; allocates, so not for the loop. */
    public String choiceTitle() {
        TaskScript s = choiceScript();
        return s == null ? "Mode 1: planner" : "Mode 2: " + s.title();
    }

    public AutoDirector director() {
        return director;
    }

    public TaskExecutor executor() {
        return exec;
    }

    /** Seconds since START; 0 before. */
    public double matchTimeS() {
        return matchT;
    }

    public int tasksStarted() {
        return tasksStarted;
    }

    @Override
    public void update(Inputs in, RobotState state, LoopContext ctx, Requests out) {
        MatchInputs.Phase phase = in.match.phase;
        boolean blue = in.match.alliance == Alliance.BLUE;
        boolean running = phase == MatchInputs.Phase.RUNNING;
        SuperState sup = state.sup;
        out.setDefault(sup.heldCount > 0 || !sup.countKnown ? Goal.HOLD : Goal.IDLE);
        if (phase == MatchInputs.Phase.INIT) {
            initLoop(in, ctx.tS);
            if (confirmed(in, ctx.tS)) {
                out.initConfirm = true;
                out.countEntry = RuleGuards.MAX_CONTROL;
            }
        }
        if (running && !started) {
            started = true;
            startTS = ctx.tS;
        }
        if (running) {
            matchT = ctx.tS - startTS;
        }
        snap.blue = blue;
        snap.fill(world.view(), state, matchT, Horizon.AUTO, ++seq);
        exec.bind(snap, blue);
        if (!running) {
            if (phase == MatchInputs.Phase.INIT) {
                if (appliedChoice != choice) {
                    applyChoice();
                }
        director.initPlan(snap);
    }
    holdStill(state);
    return;
        }
        PlannerConfig cfg = director.config();
        if (matchT >= STOP_ALL_S) {
            if (exec.status() == TaskExecution.Status.RUNNING) {
                exec.abort();
            }
            out.ask(Goal.IDLE, Requests.Source.RULE);
    out.holdFire = true;
    holdStill(state);
    return;
        }
        boolean taskRunning = exec.status() == TaskExecution.Status.RUNNING;
        int d = director.update(snap, matchT, taskRunning, exec.current(), exec.distanceToGoal(), next);
        if (d == AutoDirector.START) {
            exec.start(next);
            taskOpen = true;
            tasksStarted++;
        }
        TaskExecution.Status st = exec.tick(in, state, ctx, out, goal);
        if (taskOpen && st != TaskExecution.Status.RUNNING) {
            taskOpen = false;
            director.taskEnded(exec.current(), st == TaskExecution.Status.SUCCEEDED);
        }
        if (matchT >= cfg.lateTipReleaseS) {
            // the park drive still runs
            out.holdFire = true;
            out.fireAsked = false;
        }
        out.sweepClearByDriver = sweepClear();
        fillDock(state);
        publish();
    }

    /** No tracked ball where the shovel swings: ahead of the front face, as far as it reaches plus a ball. */
    private boolean sweepClear() {
        if (!(snap.frameAgeS < WorldView.FRAME_FRESH_S)) {
            return false; // no ball seen without a camera is not "no ball"
        }
        double c = StrictMath.cos(snap.headingRad);
        double s = StrictMath.sin(snap.headingRad);
        for (int i = 0; i < snap.ballCount; i++) {
            double dx = snap.ballX[i] - snap.xM;
            double dy = snap.ballY[i] - snap.yM;
            double ahead = c * dx + s * dy;
            double side = Math.abs(c * dy - s * dx);
            if (ahead > 0.0 && ahead < SWEEP_REACH_M + BALL_R_M && side < QbConfig.Size.EXTENT_FRONT_M + BALL_R_M) {
                return false;
            }
        }
        return true;
    }

private void holdStill(RobotState state) {
    goal.clear();
    goal.mode = DriveGoal.MODE_HOLD;
    fillDock(state);
    publish();
}
private void initLoop(Inputs in, double tS) {
        started = false;
        matchT = 0.0;
        int b = in.gamepad.buttons[0];
        int pressed = b & ~lastButtons;
        lastButtons = b;
        if ((pressed & GamepadInputs.DPAD_DOWN) != 0) {
            setChoice(choice + 1 >= choices() ? 0 : choice + 1);
        } else if ((pressed & GamepadInputs.DPAD_UP) != 0) {
            setChoice(choice - 1 < 0 ? choices() - 1 : choice - 1);
        }
        // LT is also the FLOWER pull key: a tap must not flip the check
        flowerKey.update(in.gamepad.leftTrigger[0] > 0.5, tS);
        boolean held = flowerKey.heldFor(tS) >= Bindings.Kind.HOLD_1S.holdS();
        if (held && !flowerKeyUsed) {
            TuningShadow.toggleFlowerCheck();
        }
        flowerKeyUsed = held;
        int t = TuningShadow.changeCount();
        if (t != tuningSeen && view != null) {
            tuningSeen = t;
            PlannerConfig c = PlannerConfig.from(view);
            director.setConfig(c);
            exec.setConfig(c);
            appliedChoice = -1; // re-plan from the start with the new config
        }
    }

    /** Once per hold: the crew has the turret on its stop, the lift down, and the pre-loads in the lane. */
    private boolean confirmed(Inputs in, double tS) {
        boolean held = (in.gamepad.buttons[0] & GamepadInputs.RIGHT_STICK_BUTTON) != 0
                && Math.abs(in.gamepad.leftX[0]) < DriverIntent.HANDS_OFF_STICK
                && Math.abs(in.gamepad.leftY[0]) < DriverIntent.HANDS_OFF_STICK
                && Math.abs(in.gamepad.rightX[0]) < DriverIntent.HANDS_OFF_STICK
                && Math.abs(in.gamepad.rightY[0]) < DriverIntent.HANDS_OFF_STICK;
        if (!held) {
            confirmFromS = Double.NaN;
        } else if (Double.isNaN(confirmFromS)) {
            confirmFromS = tS;
        } else if (tS - confirmFromS >= CONFIRM_HOLD_S) {
            confirmFromS = Double.POSITIVE_INFINITY;
            return true;
        }
        return false;
    }

    private void applyChoice() {
        appliedChoice = choice;
        if (exec.status() == TaskExecution.Status.RUNNING) {
            exec.abort();
        }
        taskOpen = false;
        tasksStarted = 0;
        director.reset();
        TaskScript s = choiceScript();
        director.select(s == null ? AutoDirector.MODE_PLANNER : AutoDirector.MODE_SCRIPT, s);
    }

    private void fillDock(RobotState s) {
        if (superstructure == null) {
            return;
        }
        Superstructure.DockFacts f = superstructure.dock;
        Task t = exec.current();
        boolean flower = drive != null && exec.status() == TaskExecution.Status.RUNNING
                && (t.kind == TaskKind.FLOWER_PULL || t.kind == TaskKind.FLOWER_NECTAR) && exec.phase() == 1;
        DockController d = drive != null ? drive.dock() : null;
        f.atFlowerTarget = flower;
        boolean measured = flower && (d.active() || d.state() == DockController.State.CLEAR) && !Double.isNaN(d.alongM());
        f.beyondDockM = measured ? d.alongM() - d.depthM() : Double.NaN;
        f.docked = flower && d.docked();
        f.lateralOffsetM = flower ? d.lateralM() : Double.NaN;
        f.yawErrRad = flower ? d.yawRad() : Double.NaN;
        f.drainFitsBeforePark = ParkGuard.latestStartS(director.scorer(), snap.xM, snap.yM, snap.headingRad)
                - matchT >= DRAIN_FIT_S;
    }

    private void publish() {
        Task t = exec.current();
        log.mode = director.mode();
        log.scriptStep = director.scriptIndex();
        log.nextKind = t.kind != null ? t.kind.ordinal() : -1;
        log.nextTarget = t.targetId;
        log.expectedPts = t.expectedPts;
        log.nodes = director.lastNodes;
        log.computeMs = director.lastComputeNs / 1e6;
        log.fallback = director.lastFallback;
        log.fallbacks = director.fallbacksUsed;
        log.plans = director.plansUsed;
        log.reason = director.lastReason;
        log.horizon = Horizon.AUTO.ordinal();
        log.parking = director.parking();
        log.matchS = matchT;
        taskLog.status = exec.status().ordinal();
        taskLog.phase = exec.phase();
        taskLog.distToGoalM = exec.distanceToGoal();
        taskLog.started = tasksStarted;
        kinetic.inputs(Topics.PLAN_NEXT, log);
        kinetic.inputs(Topics.TASK_STATUS, taskLog);
    }
}
