package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScorer;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * Runs one task at a time as a phase machine: a leg, then the action. It fills this loop's {@link Requests} and the
 * shared {@link DriveGoal}. Tasks arrive in the RED frame; for BLUE every pose is turned half a turn on the way out and
 * the robot's pose on the way in. Every phase has a timeout. Main thread; {@link #tick} allocates nothing.
 */
public final class TaskExecutor implements TaskExecution {
    /** Pass-through tolerance at a detour corner (m). */
    public static final double PASS_TOL_M = 0.12;
    public static final double TOL_M = 0.04;
    public static final double TOL_RAD = 0.06;
    /** The speed cap's full scale: the planner's cruise speed (m/s). */
    public static final double FULL_MPS = 1.4;
    /** The leg timeout is the planned time times this, plus {@link #TIMEOUT_PAD_S}. */
    public static final double TIMEOUT_FACTOR = 2.0;
    public static final double TIMEOUT_PAD_S = 2.0;
    /** The dwell at a ball with the intake on (s). */
    public static final double SEEN_DWELL_S = 0.4;
    /** The pull's timeout past its planned time (s). */
    public static final double PULL_PAD_S = 3.0;
    /** Full speed: the planner times the leg into PARK that way. */
    public static final double INTO_PARK_CAP = 1.0;
    public static final double RELOCALIZE_DWELL_S = 0.5;

    private static final int P_LEG = 0;
    private static final int P_ACT = 1;
    private static final int P_DONE = 2;

    private final Task task = new Task();
    private Status status = Status.IDLE;
    private PlannerConfig cfg;
    private WorldSnapshot snap;
    private boolean blue;
    private int phase;
    private int sub;
    private double phaseS;
    private double insideS;
    private double sinceFireS;
    private int fired;
    private int heldAtStart;
    private boolean shovelLeft;
    private boolean upAtStart;
    private boolean upKnown;
    // the leg: corners, then the goal (RED frame)
    private final double[] corners = new double[2 * DetourLegTimes.MAX_CORNERS];
    private int cornerCount;
    private int cornerIdx;
    private boolean legPlanned;
    private double legCap;
    private double legTimeoutS;
    private final double[] lane = new double[Lanes.OUT_LEN];
    private final double[] flip = new double[3];
    // the robot pose this loop (RED frame)
    private double rx;
    private double ry;
    private double rh;
    /** Distance to the running leg's goal (m; NaN when no leg). */
    private double distToGoal = Double.NaN;

    public TaskExecutor(PlannerConfig cfg) {
        this.cfg = cfg;
    }

    public void setConfig(PlannerConfig c) {
        cfg = c;
    }

    /** The snapshot the lane geometry reads, refreshed every loop. */
    public void bind(WorldSnapshot s, boolean blueAlliance) {
        snap = s;
        blue = blueAlliance;
    }

    @Override
    public void start(Task t) {
        task.copyFrom(t);
        status = Status.RUNNING;
        phase = P_LEG;
        sub = 0;
        phaseS = 0.0;
        insideS = 0.0;
        sinceFireS = 0.0;
        fired = 0;
        heldAtStart = -1;
        shovelLeft = false;
        upKnown = false;
        legPlanned = false;
        distToGoal = Double.NaN;
    }

    @Override
    public void abort() {
        if (status == Status.RUNNING) {
            status = Status.ABORTED;
        }
        distToGoal = Double.NaN;
    }

    @Override
    public Status status() {
        return status;
    }

    @Override
    public Task current() {
        return task;
    }

    public double distanceToGoal() {
        return distToGoal;
    }

    /** 0 leg, 1 action, 2 done. */
    public int phase() {
        return phase;
    }

    @Override
    public Status tick(Inputs in, RobotState s, LoopContext ctx, Requests req, DriveGoal goal) {
        goal.clear();
        if (status != Status.RUNNING) {
            goal.mode = DriveGoal.MODE_HOLD;
            return status;
        }
        double dt = ctx.dtS > 0.0 && ctx.dtS < 1.0 ? ctx.dtS : 0.0;
        phaseS += dt;
        lastDt = dt;
        toRed(s.xM, s.yM, s.headingRad);
        SuperState sup = s.sup;
        if (heldAtStart < 0) {
            heldAtStart = sup.heldCount;
        }
        if (sup.ballFired) {
            fired++;
            sinceFireS = 0.0;
        } else {
            sinceFireS += dt;
        }
        goal.taskKind = task.kind.ordinal();
        switch (task.kind) {
            case SHOOT:
                shoot(sup, req, goal);
                break;
            case COLLECT_GARDEN:
            case COLLECT_LANE:
                lanePickup(sup, req, goal);
                break;
            case COLLECT_SEEN:
            case COLLECT_SPILL:
            case COLLECT_LOADING_ZONE:
                ballPickup(sup, req, goal);
                break;
            case FLOWER_PULL:
            case FLOWER_NECTAR:
                flower(sup, req, goal);
                break;
            case PARK:
            case HIDE:
                park(req, goal);
                break;
            case WAIT_FOR_TIP:
    waitForTip(goal);
                break;
            case RELOCALIZE:
    relocalize(goal);
                break;
            case SCAN:
    scan(goal);
                break;
            case YIELD:
            default:
                hold(goal);
                if (phaseS >= (task.durationS > 0.0 ? task.durationS : cfg.yieldS)) {
                    finish(Status.SUCCEEDED);
                }
                break;
        }
        return status;
    }

    private void shoot(SuperState sup, Requests req, DriveGoal goal) {
        boolean intoPark = task.targetId >= TaskScorer.SHOT_INTO_PARK;
        boolean here = task.targetId == PlanField.SPOT_HERE || Double.isNaN(task.xM);
        req.fireMode = FireMode.AUTO_SCORE;
        if (!intoPark || here || phase != P_LEG) {
            req.ask(Goal.SCORE, Requests.Source.AUTO);
        }
        int want = task.count > 0 ? task.count : 4;
        if (phase == P_LEG && !here) {
            if (task.targetId == PlanField.SPOT_LA) {
                // the audience lane: the run-up, then the lane at the sweep speed, firing
                if (sub == 0) {
                    req.holdFire = true;
                    if (leg(goal, PlanField.LA0_X, PlanField.LA0_Y, task.headingRad, 1.0, PASS_TOL_M)) {
                        sub = 1;
                        insideS = 0.0;
                    }
                    return;
                }
                boolean arrived = pose(goal, task.xM, task.yM, task.headingRad, cfg.laneSweepMps / FULL_MPS, TOL_M * 2);
                req.fireAsked = fired < want;
                req.holdFire = !req.fireAsked;
                if (arrived || fired >= want || emptied(sup)) {
                    finish(fired > 0 ? Status.SUCCEEDED : Status.FAILED);
                }
                return;
            }
            if (intoPark) {
                boolean arrived = leg(goal, task.xM, task.yM, task.headingRad, INTO_PARK_CAP, TOL_M);
                if (arrived) {
                    // SCORE outranks PARK in the goal table, so the arrival loop asks PARK alone
                    req.ask(Goal.PARK, Requests.Source.AUTO);
                    finish(Status.SUCCEEDED);
                    return;
                }
                req.ask(Goal.SCORE, Requests.Source.AUTO);
                req.fireAsked = fired < want && !emptied(sup);
                req.holdFire = !req.fireAsked;
                return;
            }
            req.holdFire = true;
            if (!leg(goal, task.xM, task.yM, task.headingRad, 1.0, TOL_M)) {
                return;
            }
            enter(P_ACT);
        } else if (phase == P_LEG) {
            enter(P_ACT);
        }
        hold(goal);
        req.fireAsked = true;
        req.holdFire = false;
        if (fired >= want || emptied(sup)) {
            req.fireAsked = false;
            finish(Status.SUCCEEDED);
            return;
        }
        if (sinceFireS >= cfg.shotRefuseS + cfg.spinupS && phaseS >= cfg.shotRefuseS + cfg.spinupS) {
            finish(fired > 0 ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    private static boolean emptied(SuperState sup) {
        return sup.countKnown && sup.heldCount == 0;
    }

    private void lanePickup(SuperState sup, Requests req, DriveGoal goal) {
        int id = task.kind == TaskKind.COLLECT_GARDEN ? Lanes.GARDEN : task.targetId;
        if (phase == P_LEG) {
            if (!Lanes.lane(id, snap, cfg, lane)) {
                // no geometry (the row is gone)
                finish(Status.FAILED);
                hold(goal);
                return;
            }
            if (leg(goal, lane[Lanes.SX], lane[Lanes.SY], lane[Lanes.H], 1.0, TOL_M * 2)) {
                enter(P_ACT);
                heldAtStart = sup.heldCount;
            }
            if (phase == P_LEG) {
                return;
            }
        }
        req.ask(Goal.COLLECT, Requests.Source.AUTO);
        double ex = Double.isNaN(task.xM) ? lane[Lanes.EX] : task.xM;
        double ey = Double.isNaN(task.yM) ? lane[Lanes.EY] : task.yM;
        double eh = Double.isNaN(task.headingRad) ? lane[Lanes.H] : task.headingRad;
        double sweepS = id == Lanes.GARDEN ? cfg.gardenSweepS : lane[Lanes.LEN] / cfg.laneSweepMps;
        boolean arrived = pose(goal, ex, ey, eh, cfg.laneSweepMps / FULL_MPS, TOL_M);
        boolean full = sup.countKnown && sup.heldCount >= 4
                || (sup.ledFlags & SuperState.LED_INTAKE_HELD) != 0;
        if (arrived || full) {
            finish(Status.SUCCEEDED);
        } else if (phaseS > sweepS * TIMEOUT_FACTOR + TIMEOUT_PAD_S) {
            finish(sup.heldCount > heldAtStart ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    private void ballPickup(SuperState sup, Requests req, DriveGoal goal) {
        if (phase == P_LEG) {
            if (dist(task.xM, task.yM) < 0.4) {
                req.ask(Goal.COLLECT, Requests.Source.AUTO);
            }
if (stillOnLeg(goal, 0.8, TOL_M * 2)) {
    return;
}
}
req.ask(Goal.COLLECT, Requests.Source.AUTO);
hold(goal);
        if (sup.heldCount > heldAtStart || phaseS >= SEEN_DWELL_S) {
            finish(sup.heldCount > heldAtStart ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    private void flower(SuperState sup, Requests req, DriveGoal goal) {
        int f = task.targetId < 0 || task.targetId >= PlanField.OUR_FLOWERS ? 0 : task.targetId;
        if (phase == P_LEG) {
            if (leg(goal, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f), 1.0, TOL_M)) {
                enter(P_ACT);
                heldAtStart = sup.heldCount;
            }
            if (phase == P_LEG) {
                return;
            }
        }
        req.ask(Goal.FLOWER, Requests.Source.AUTO);
        if (task.kind == TaskKind.FLOWER_PULL) {
            req.shovel = Requests.ShovelAsk.FLOWER_PULL;
        }
        // the drive step docks on a MODE_POSE goal tagged with the task kind
        out(goal, PlanField.dockX(f), PlanField.dockY(f), PlanField.dockH(f));
        goal.mode = DriveGoal.MODE_POSE;
        goal.speedCap = 0.5;
        goal.tolM = TOL_M;
        goal.tolRad = TOL_RAD;
        distToGoal = dist(PlanField.dockX(f), PlanField.dockY(f));
        boolean out = sup.shovel != SuperState.Shovel.STOW && sup.shovel != SuperState.Shovel.GATE;
shovelLeft |= out;
        boolean back = shovelLeft && !out;
        double limit = cfg.flowerPullS * cfg.timeP90Factor + PULL_PAD_S;
        if (back || phaseS > limit || sup.shovel == SuperState.Shovel.FAULT) {
            finish(sup.heldCount > heldAtStart || back ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    private void park(Requests req, DriveGoal goal) {
        req.ask(Goal.PARK, Requests.Source.AUTO);
if (phase == P_LEG && stillOnLeg(goal, 1.0, TOL_M)) {
    return;
}
        hold(goal);
        if (phaseS >= cfg.parkSettleS) {
            finish(Status.SUCCEEDED);
        }
    }

    private void waitForTip(DriveGoal goal) {
        hold(goal);
        if (snap != null) {
            if (!upKnown) {
                upKnown = true;
                upAtStart = snap.ourUpIsAudience;
            } else if (snap.ourUpIsAudience != upAtStart) {
                finish(Status.SUCCEEDED);
                return;
            }
        }
        double limit = task.durationS > 0.0 ? task.durationS : cfg.tipConfirmS * 3.0;
        if (phaseS >= limit) {
            finish(Status.SUCCEEDED);
        }
    }

    private void relocalize(DriveGoal goal) {
if (phase == P_LEG && stillOnLeg(goal, 0.8, TOL_M * 2)) {
    return;
}
        hold(goal);
        if (phaseS >= RELOCALIZE_DWELL_S) {
            finish(Status.SUCCEEDED);
        }
    }

    private void scan(DriveGoal goal) {
        // turn in place to the scan heading while the camera dwells
pose(goal, Double.isNaN(task.xM) ? rx : task.xM, Double.isNaN(task.yM) ? ry : task.yM,
        Double.isNaN(task.headingRad) ? rh : task.headingRad, 0.5, TOL_M * 3);
if (phaseS >= cfg.scanS) {
    finish(Status.SUCCEEDED);
}
    }

/** Drives the task's own pose as the leg; false once the action may run (also in the loop the leg times out). */
private boolean stillOnLeg(DriveGoal goal, double cap, double tol) {
    if (leg(goal, task.xM, task.yM, task.headingRad, cap, tol)) {
        enter(P_ACT);
    }
    return phase == P_LEG;
}
private void enter(int p) {
        phase = p;
        phaseS = 0.0;
        insideS = 0.0;
        sinceFireS = 0.0;
        legPlanned = false;
        distToGoal = Double.NaN;
    }

    private void finish(Status s) {
        status = s;
        phase = P_DONE;
        distToGoal = Double.NaN;
    }

    /** Plans the detour corners and the timeout. */
    private void planLeg(double x, double y, double h, double cap) {
        cornerCount = DetourLegTimes.route(rx, ry, x, y, corners);
        cornerIdx = 0;
        legCap = cap;
legTimeoutS = TIMEOUT_FACTOR * (dist(x, y) / (FULL_MPS * 0.8) + 0.5) + TIMEOUT_PAD_S;
        legPlanned = true;
    }

    /** Drives to (x, y, h) through the corners; true once settled there. Past its timeout the task ends FAILED. */
    private boolean leg(DriveGoal goal, double x, double y, double h, double cap, double tol) {
        if (!legPlanned) {
            planLeg(x, y, h, cap);
        }
        if (phaseS > legTimeoutS) {
            finish(Status.FAILED);
            hold(goal);
            return false;
        }
        while (cornerIdx < cornerCount) {
            double cx = corners[2 * cornerIdx];
            double cy = corners[2 * cornerIdx + 1];
            if (dist(cx, cy) <= PASS_TOL_M) {
                cornerIdx++;
                continue;
            }
            out(goal, cx, cy, h);
            goal.mode = DriveGoal.MODE_POSE;
            goal.speedCap = legCap;
            goal.tolM = PASS_TOL_M;
            goal.tolRad = StrictMath.PI;
            distToGoal = dist(x, y);
            return false;
        }
        return pose(goal, x, y, h, cap, tol);
    }

    /** A finishing move; true once inside the tolerances for {@code arriveHoldS}. */
    private boolean pose(DriveGoal goal, double x, double y, double h, double cap, double tol) {
        out(goal, x, y, h);
        goal.mode = DriveGoal.MODE_POSE;
        goal.speedCap = cap;
        goal.tolM = tol;
        goal.tolRad = TOL_RAD;
        double d = dist(x, y);
        distToGoal = d;
        double he = StrictMath.abs(FieldFrames.wrapRad(h - rh));
        if (d <= tol && he <= TOL_RAD * 2.0) {
            insideS += lastDt;
        } else {
            insideS = 0.0;
        }
        return d <= tol && insideS >= cfg.arriveHoldS;
    }

    private double lastDt;

    private void hold(DriveGoal goal) {
        goal.mode = DriveGoal.MODE_HOLD;
        out(goal, rx, ry, rh);
    }

    /** Writes a RED-frame goal into the field-frame drive goal. */
    private void out(DriveGoal goal, double x, double y, double h) {
        if (blue) {
            FieldFrames.flip(x, y, h, flip);
            goal.goalXM = flip[0];
            goal.goalYM = flip[1];
            goal.goalHeadingRad = flip[2];
        } else {
            goal.goalXM = x;
            goal.goalYM = y;
            goal.goalHeadingRad = h;
        }
    }

    private void toRed(double x, double y, double h) {
        if (blue) {
            FieldFrames.flip(x, y, h, flip);
            rx = flip[0];
            ry = flip[1];
            rh = flip[2];
        } else {
            rx = x;
            ry = y;
            rh = h;
        }
    }

    private double dist(double x, double y) {
        double dx = x - rx;
        double dy = y - ry;
        return StrictMath.sqrt(dx * dx + dy * dy);
    }
}
