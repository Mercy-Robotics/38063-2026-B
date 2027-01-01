package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/**
 * The AUTONOMOUS mode's default {@link TaskExecution}: SHOOT, the COLLECT kinds, PARK, and short holds (SCAN, YIELD,
 * WAIT_FOR_TIP, HIDE); any other kind fails at once. A task past its time box fails, except PARK, which holds until the
 * forced park takes over. SHOOT asks for fire all the way: the fire gate decides when.
 */
public final class BasicTaskExecution implements TaskExecution {
    /** Empty this long ends a SHOOT (s). */
    public static final double EMPTY_S = 0.5;
    /** The capture drive's speed cap (fraction of full). */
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
    @Override
    public void start(Task t) {
        task.copyFrom(t);
        status = Status.RUNNING;
        started = false;
        capturing = false;
        staged = false;
        emptySinceS = Double.NaN;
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
                scan(s, tS, goal);
                break;
            case YIELD:
            case WAIT_FOR_TIP:
            case HIDE:
                to(goal, DriveGoal.MODE_HOLD, s.xM, s.yM, s.headingRad);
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

    /**
     * Drives to the look point nose first. It ends every half second, so a ball that comes into view is planned at once;
     * the planner keeps the point until the robot is there.
     */
    private void scan(RobotState s, double tS, DriveGoal goal) {
        double d = StrictMath.hypot(task.xM - s.xM, task.yM - s.yM);
        if (d < APPROACH_TOL_M && Math.abs(FieldFrames.wrapRad(task.headingRad - s.headingRad)) < 0.15) {
            to(goal, DriveGoal.MODE_HOLD, s.xM, s.yM, s.headingRad);
        } else if (d < APPROACH_TOL_M) {
            to(goal, DriveGoal.MODE_POSE, s.xM, s.yM, task.headingRad); // turn to face the place
        } else {
            double nose = d > 0.6 ? StrictMath.atan2(task.yM - s.yM, task.xM - s.xM) : task.headingRad;
            to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, nose);
            goal.tolM = APPROACH_TOL_M;
            goal.tolRad = 0.15;
            goal.speedCap = 0.8;
        }
        if (tS - startS > 0.5) {
            status = Status.SUCCEEDED;
        }
    }

    private static void to(DriveGoal goal, int mode, double xM, double yM, double headingRad) {
        goal.mode = mode;
        goal.goalXM = xM;
        goal.goalYM = yM;
        goal.goalHeadingRad = headingRad;
    }

    private void shoot(RobotState s, int held, double tS, Requests req, DriveGoal goal) {
        to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, task.headingRad);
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
     * A path to the staging point {@link RulePlanner#PARK_STAGE_M} out, then the straight-in move and a hold on the
     * spot.
     */
    private void park(RobotState s, Requests req, DriveGoal goal) {
        req.ask(Goal.PARK, Requests.Source.ASSIST);
        double ap = task.headingRad;
        double sx = task.xM - RulePlanner.PARK_STAGE_M * StrictMath.cos(ap);
        double sy = task.yM - RulePlanner.PARK_STAGE_M * StrictMath.sin(ap);
        if (!staged && (StrictMath.hypot(sx - s.xM, sy - s.yM) <= PARK_STAGE_TOL_M
                || StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) <= PARK_STAGE_TOL_M)) {
            staged = true;
        }
        goal.tolRad = 0.07;
        if (!staged) {
            to(goal, DriveGoal.MODE_PATH, sx, sy, task.headingRad);
            goal.tolM = PARK_STAGE_TOL_M;
            goal.speedCap = 0.8;
            return;
        }
        to(goal, DriveGoal.MODE_POSE, task.xM, task.yM, task.headingRad);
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
            to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, task.headingRad);
            goal.tolM = APPROACH_TOL_M;
            goal.tolRad = 0.15;
            goal.speedCap = 0.8;
            // The roller runs over the last half meter so a ball met early is taken too.
            if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) < 0.5) {
                req.ask(Goal.COLLECT, Requests.Source.ASSIST);
            }
            double headErr = Math.abs(FieldFrames.wrapRad(task.headingRad
                    - s.headingRad));
            if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) <= APPROACH_TOL_M && headErr < 0.2) {
                capturing = true;
                phaseS = tS;
            }
            return;
        }
        double through = RulePlanner.APPROACH_M + RulePlanner.THROUGH_M - StaticKeepOuts.HALF_SIDE_M;
        to(goal, DriveGoal.MODE_POSE, task.xM + ux * through, task.yM + uy * through, task.headingRad);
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
}
