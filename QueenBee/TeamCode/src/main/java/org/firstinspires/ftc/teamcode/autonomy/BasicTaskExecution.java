package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/**
 * The AUTONOMOUS mode's task runner (AUTONOMY.md 6.5 and 9): a small {@link TaskExecution} for the TeleOp tasks until
 * lane A's {@code TaskExecutor} (the AUTO command trees) is wired in its place. One task at a time; each loop it writes
 * this loop's {@link Requests} asks (source ASSIST) and the {@link DriveGoal}.
 * <ul>
 *   <li><b>SHOOT</b>: PATH to the score spot with {@code Goal.SCORE} and the AUTO_SCORE fire asked all the way (the
 *   fire gate decides when, as with the RT assist); SUCCEEDED once empty for {@link #EMPTY_S}.</li>
 *   <li><b>COLLECT_*</b>: PATH to the approach pose (facing the ball), then the capture drive straight through the ball
 *   at {@link #CAPTURE_CAP} with {@code Goal.COLLECT}; SUCCEEDED on a held-count rise, FAILED when the drive ends
 *   without one.</li>
 *   <li><b>PARK</b>: a live path to the staging point on the straight-in line, then the straight-in pose move onto the
 *   spot and a hold there (no time box: it runs to the end; the forced park takes over from the spot).</li>
 *   <li><b>SCAN</b>, <b>YIELD</b>, <b>WAIT_FOR_TIP</b>, <b>HIDE</b>: HOLD for 0.5 s, then SUCCEEDED (re-plan).</li>
 *   <li>Any other kind (FLOWER pulls, RELOCALIZE) is refused: FAILED at once.</li>
 * </ul>
 * Every task has a time box ({@code Task.deadlineS}, or {@link #DEFAULT_BOX_S} from its start). Allocation-free.
 */
public final class BasicTaskExecution implements TaskExecution {
    /** Empty this long ends a SHOOT (s). */
    public static final double EMPTY_S = 0.5;
    /** The capture drive's speed cap (fraction of full) [TUNE]. */
    public static final double CAPTURE_CAP = 0.45;
    /** The park's straight-in speed cap. */
    public static final double PARK_CAP = 0.5;
    /** The park's staging point counts as reached this close (m). */
    public static final double PARK_STAGE_TOL_M = 0.10;
    /** At the approach pose within this (m) the capture drive starts. */
    public static final double APPROACH_TOL_M = 0.08;
    /** A task with no deadline gets this time box (s). */
    public static final double DEFAULT_BOX_S = 10.0;
    /** The capture drive's own time box (s). */
    public static final double CAPTURE_BOX_S = 2.5;

    private final Task task = new Task();
    private Status status = Status.IDLE;
    private double startS = Double.NaN;
    private double phaseS = Double.NaN;
    private int startHeld;
    private boolean capturing;
    private boolean staged;
    private double emptySinceS = Double.NaN;
    private boolean started;
    private long tasks;

    @Override
    public void start(Task t) {
        task.copyFrom(t);
        status = Status.RUNNING;
        started = false;
        capturing = false;
        staged = false;
        emptySinceS = Double.NaN;
        tasks++;
    }

    @Override
    public Status tick(Inputs in, RobotState s, LoopContext ctx, Requests req, DriveGoal goal) {
        goal.clear();
        if (status != Status.RUNNING) {
            return status;
        }
        double tS = ctx.tS;
        int held = s.sup.countKnown ? s.sup.heldCount : 0;
        if (!started) {
            started = true;
            startS = tS;
            phaseS = tS;
            startHeld = held;
        }
        double box = task.deadlineS > startS ? task.deadlineS : startS + DEFAULT_BOX_S;
        if (tS > box && task.kind != TaskKind.PARK) {
            status = Status.FAILED;
            return status;
        }
        goal.taskKind = task.kind.ordinal();
        switch (task.kind) {
            case SHOOT:
                shoot(s, held, tS, req, goal);
                break;
            case COLLECT_GARDEN:
            case COLLECT_SPILL:
            case COLLECT_SEEN:
            case COLLECT_LANE:
            case COLLECT_LOADING_ZONE:
                collect(s, held, tS, req, goal);
                break;
            case PARK:
                park(s, req, goal);
                break;
            case SCAN:
            case YIELD:
            case WAIT_FOR_TIP:
            case HIDE:
                goal.mode = DriveGoal.MODE_HOLD;
                goal.goalXM = s.xM;
                goal.goalYM = s.yM;
                goal.goalHeadingRad = s.headingRad;
                if (tS - startS > 0.5) {
                    status = Status.SUCCEEDED;
                }
                break;
            default:
                status = Status.FAILED;
                break;
        }
        return status;
    }

    private void shoot(RobotState s, int held, double tS, Requests req, DriveGoal goal) {
        goal.mode = DriveGoal.MODE_PATH;
        goal.goalXM = task.xM;
        goal.goalYM = task.yM;
        goal.goalHeadingRad = task.headingRad;
        goal.tolM = 0.05;
        goal.tolRad = 0.1;
        goal.speedCap = 0.8;
        req.fireAsked = true;
        req.fireMode = FireMode.AUTO_SCORE;
        req.ask(Goal.SCORE, Requests.Source.ASSIST);
        if (held == 0 && s.sup.countKnown) {
            if (Double.isNaN(emptySinceS)) {
                emptySinceS = tS;
            } else if (tS - emptySinceS >= EMPTY_S) {
                status = Status.SUCCEEDED;
            }
        } else {
            emptySinceS = Double.NaN;
        }
    }

    /**
     * PARK: a live path to the staging point {@link RulePlanner#PARK_STAGE_M} out on the straight-in line, then the
     * straight-in pose move at {@link #PARK_CAP} and a hold on the spot; never ends by itself (the forced park takes
     * over at its time and finishes from the spot, AUTO-PLANNER.md 12.3).
     */
    private void park(RobotState s, Requests req, DriveGoal goal) {
        req.ask(Goal.PARK, Requests.Source.ASSIST);
        double ap = task.headingRad;                         // the spot faces the wall: the straight-in heading
        double sx = task.xM - RulePlanner.PARK_STAGE_M * StrictMath.cos(ap);
        double sy = task.yM - RulePlanner.PARK_STAGE_M * StrictMath.sin(ap);
        if (!staged && (StrictMath.hypot(sx - s.xM, sy - s.yM) <= PARK_STAGE_TOL_M
                || StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) <= PARK_STAGE_TOL_M)) {
            staged = true;
        }
        goal.goalHeadingRad = task.headingRad;
        goal.tolRad = 0.07;
        if (!staged) {
            goal.mode = DriveGoal.MODE_PATH;
            goal.goalXM = sx;
            goal.goalYM = sy;
            goal.tolM = PARK_STAGE_TOL_M;
            goal.speedCap = 0.8;
            return;
        }
        goal.mode = DriveGoal.MODE_POSE;
        goal.goalXM = task.xM;
        goal.goalYM = task.yM;
        goal.tolM = 0.03;
        goal.speedCap = PARK_CAP;
    }

    private void collect(RobotState s, int held, double tS, Requests req, DriveGoal goal) {
        if (held > startHeld) {
            status = Status.SUCCEEDED;
            return;
        }
        double ux = StrictMath.cos(task.headingRad);
        double uy = StrictMath.sin(task.headingRad);
        if (!capturing) {
            goal.mode = DriveGoal.MODE_PATH;
            goal.goalXM = task.xM;
            goal.goalYM = task.yM;
            goal.goalHeadingRad = task.headingRad;
            goal.tolM = APPROACH_TOL_M;
            goal.tolRad = 0.15;
            goal.speedCap = 0.8;
            // the roller runs in the last half meter so a ball met early is taken too
            if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) < 0.5) {
                req.ask(Goal.COLLECT, Requests.Source.ASSIST);
            }
            double headErr = Math.abs(org.firstinspires.ftc.teamcode.game.FieldFrames.wrapRad(task.headingRad
                    - s.headingRad));
            if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) <= APPROACH_TOL_M && headErr < 0.2) {
                capturing = true;
                phaseS = tS;
            }
            return;
        }
        double through = RulePlanner.APPROACH_M + RulePlanner.THROUGH_M - org.firstinspires.ftc.teamcode.nav.avoid
                .StaticKeepOuts.HALF_SIDE_M;
        goal.mode = DriveGoal.MODE_POSE;
        goal.goalXM = task.xM + ux * through;
        goal.goalYM = task.yM + uy * through;
        goal.goalHeadingRad = task.headingRad;
        goal.tolM = 0.03;
        goal.tolRad = 0.1;
        goal.speedCap = CAPTURE_CAP;
        req.ask(Goal.COLLECT, Requests.Source.ASSIST);
        if (tS - phaseS > CAPTURE_BOX_S) {
            status = Status.FAILED;
        }
    }

    @Override
    public void abort() {
        if (status == Status.RUNNING) {
            status = Status.ABORTED;
        }
    }

    @Override
    public Status status() {
        return status;
    }

    @Override
    public Task current() {
        return task;
    }

    /** Tasks started (logs). */
    public long tasks() {
        return tasks;
    }

    public void reset() {
        status = Status.IDLE;
        task.clear();
        started = false;
        capturing = false;
        staged = false;
    }
}
