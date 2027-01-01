package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.PartnerModel;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScorer;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.ShovelPose;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * Runs one task at a time as a phase machine: a leg, then the action. It fills this loop's {@link Requests} and the
 * shared {@link DriveGoal}. Tasks arrive in the RED frame; for BLUE every pose is turned half a turn on the way out and
 * the robot's pose on the way in. Every phase has a timeout. Main thread; {@link #tick} allocates nothing.
 */
public final class TaskExecutor implements TaskExecution {
    /** Pass-through tolerance at a detour corner (m). */
    /** A feed shows a ball the count missed within this (s). */
    public static final double ROW_EMPTY_S = 0.5;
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
    /** Up to the FLOWER, or back, takes at most this long (s) [est]. */
    public static final double DRIVE_IN_S = 2.0;
    /** A ball in the mouth is counted within this long (s) [est]. */
    public static final double TAKE_IN_S = 0.4;
    /** Full speed: the planner times the leg into PARK that way. */
    public static final double INTO_PARK_CAP = 1.0;
    public static final double RELOCALIZE_DWELL_S = 0.5;

    /** The shovel gets this long at the pre-dock to swing out before the shots (s); then they go with it stowed. */
    public static final double READY_WAIT_S = 1.0;
    /** Without a shot this long after the drain, the rest of the volley leaves with the robot (s). */
    public static final double DOCK_SHOT_GAP_S = 2.5;
    /** Longest reverse that empties the corner pocket before a pull (s). */
    public static final double POCKET_PURGE_S = 0.6;
    /** Straight out from a dock this far (m): past where the shovel may swing in, so the leg does not brake for it. */
    public static final double UNDOCK_M = 0.45;

    /** Longest wait at a spot for the CELL that comes up next (s): a full swing and its settling. */
    public static final double NEXT_CELL_WAIT_S = 5.0;

    /** A leg across these (m) passes the donor partner, from its row of balls to its far side. */
    private static final double PARTNER_LOW_M = PlannerConfig.P6_ROW_Y_M;
    /** The turn starts this far below the partner's row (m): our half diagonal. */
    private static final double TURN_BELOW_M = 0.32;
    /** At the end of a sweep into a wall with balls still missing (s). */
    private static final double WALL_DWELL_S = 0.25;
    /** A second try aims this far back from the lane's end, and turns around {@link #PASS_TOL_M} short of it (m). */
    private static final double RETRY_BACK_M = 0.23;
    /** Later in AUTO a second try (1.5 s) ends too late for the TIP: the balls aboard go at once (s). */
    private static final double RETRY_UNTIL_S = 25.7;
    private static final double PARTNER_HIGH_M = PARTNER_LOW_M + 0.45;

    /** With the shovel out, the dock takes over this near the pre-dock (m). */
    private static final double READY_NEAR_M = 0.3;

    /** A leg that stays within this (m) for this long (s) is blocked; longer than the fall hold. */
    private static final double STALL_M = 0.05;
    public static final double STALL_S = 2.0;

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
    private boolean atDock;
    private boolean drovenIn;
    private double driveInS;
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
        atDock = false;
        drovenIn = false;
        driveInS = 0.0;
        phaseS = 0.0;
        insideS = 0.0;
        sinceFireS = 0.0;
        fired = 0;
        heldAtStart = -1;
        shovelLeft = false;
        upKnown = false;
        legPlanned = false;
        distToGoal = Double.NaN;
        readyS = 0.0;
        shovelOut = false;
        retried = false;
        purgeS = 0.0;
        undockX = Double.NaN;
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
        placed = s.poseValid && s.loc.trust != Trust.LOST; // without a pose the drive waits, which is no stall
        toRed(s.xM, s.yM, s.headingRad);
        SuperState sup = s.sup;
        undocking = sup.shovel == SuperState.Shovel.BACK_OFF;
        // the balls in the up CELL tip it: the rest are for the other CELL
        cellDone = s.shot.nextCell;
        nextCellHere = cellDone && s.shot.feasible;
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
        req.ownNectar = spillAboard;
        // every AUTO spot scores from the low height: no wait for the rise, and the kick of a full lane reaches the wheels
        req.liftLow = true;
        req.fireMode = FireMode.AUTO_SCORE;
        if (!intoPark || here || phase != P_LEG) {
            req.ask(Goal.SCORE, Requests.Source.AUTO);
        }
        int want = task.count > 0 ? task.count : 4;
        // a fire-all stop in front of the rear FLOWER comes right before its pull: the shovel is out first
        boolean ready = !here && !undocking && task.targetId == PlanField.SPOT_FR_PRE && task.count >= RuleGuards.MAX_CONTROL
                && readyS <= READY_WAIT_S && (snap == null || snap.flowerPollen[1] >= 1.0); // no pull follows at an empty one
        if (ready) {
            req.shovel = Requests.ShovelAsk.READY;
        }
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
            if (sup.shovel == SuperState.Shovel.SWEEP_IN && (task.targetId == PlanField.SPOT_FR_DOCK
                    || task.targetId == PlanField.SPOT_FR_PRE)) {
                hold(goal); // the spot is toward the FLOWER: the shovel first
                return;
            }
            shovelOut |= sup.shovel == SuperState.Shovel.SWEEP_OUT && sup.shovelPose == ShovelPose.INSERT;
            if (ready && !shovelOut) {
                // it swings on the way, and the robot goes no nearer than the pre-dock until it is out
                leg(goal, PlanField.preX(1), PlanField.preY(1), PlanField.dockH(1), 1.0, TOL_M);
                readyS += distToGoal < PASS_TOL_M ? lastDt : 0.0;
                return;
            }
            // any good shot of that CELL on the way will do: stop there
            boolean good = !ready && task.targetId >= 0
                    && PlanField.shotQuality(rx, ry, rh, PlanField.spotAudience(task.targetId)) >= 1.0;
            if (!good && !leg(goal, task.xM, task.yM, task.headingRad, 1.0, TOL_M)) {
                return;
            }
            enter(P_ACT);
        } else if (phase == P_LEG) {
            enter(P_ACT);
        }
        hold(goal);
        if (undocking) {
            req.shovel = Requests.ShovelAsk.READY; // balls left from a pull go from the dock too
        }
        req.fireAsked = true;
        req.holdFire = false;
        if (fired >= want || emptied(sup)) {
            req.fireAsked = false;
            rowAboard = false;
            spillAboard = false;
            finish(Status.SUCCEEDED);
            return;
        }
        // the pre-loads all go: one left aboard makes five with the GARDEN's four (G407), and the first TIP is surer
        if (cellDone && fired > 0 && !nextCellHere && sup.launchCount >= RuleGuards.MAX_CONTROL) {
            req.fireAsked = false;
            finish(Status.SUCCEEDED);
            return;
        }
        if (nextCellHere && phaseS < NEXT_CELL_WAIT_S) {
            return; // it comes up within reach: these balls go then
        }
        if (sinceFireS >= cfg.shotRefuseS + cfg.spinupS && phaseS >= cfg.shotRefuseS + cfg.spinupS) {
            finish(fired > 0 ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    /** The count reads empty. A row's balls enter side by side and count as fewer, so after one it must stay empty. */
    private boolean emptied(SuperState sup) {
        boolean empty = sup.countKnown && sup.heldCount == 0;
        emptyS = empty ? emptyS + lastDt : 0.0;
        return empty && (!rowAboard || emptyS >= ROW_EMPTY_S);
    }

    private void lanePickup(SuperState sup, Requests req, DriveGoal goal) {
        int id = task.kind == TaskKind.COLLECT_GARDEN ? Lanes.GARDEN : task.targetId;
        goal.besidePartner = id == Lanes.PARTNER_DROP;
        if (phase == P_LEG) {
            if (!Lanes.lane(id, snap, cfg, lane)) {
                // no geometry (the row is gone)
                finish(Status.FAILED);
                hold(goal);
                return;
            }
            double sx = lane[Lanes.SX];
            double sy = lane[Lanes.SY];
            if (retried) {
                sx = lane[Lanes.EX] - RETRY_BACK_M * StrictMath.cos(lane[Lanes.H]);
                sy = lane[Lanes.EY] - RETRY_BACK_M * StrictMath.sin(lane[Lanes.H]);
            }
            if (leg(goal, sx, sy, lane[Lanes.H], 1.0, TOL_M * 2)
                    || (retried || id == Lanes.SPILL_ROW) && status == Status.RUNNING && distToGoal < PASS_TOL_M) {
                enter(P_ACT);
                heldAtStart = sup.heldCount;
            }
            if (phase == P_LEG) {
                if (retried) {
                    req.ask(Goal.COLLECT, Requests.Source.AUTO);
                }
                return;
            }
        }
        req.ask(Goal.COLLECT, Requests.Source.AUTO);
        double ex = Double.isNaN(task.xM) ? lane[Lanes.EX] : task.xM;
        double ey = Double.isNaN(task.yM) ? lane[Lanes.EY] : task.yM;
        double eh = Double.isNaN(task.headingRad) ? lane[Lanes.H] : task.headingRad;
        double sweepS = id == Lanes.GARDEN ? cfg.gardenSweepS : lane[Lanes.LEN] / cfg.laneSweepMps;
        boolean arrived = pose(goal, ex, ey, eh, cfg.laneSweepMps / FULL_MPS, TOL_M);
        boolean full = sup.countKnown && sup.heldCount >= (id == Lanes.SPILL_ROW ? Lanes.SPILL_BALLS : 4);
        req.ownNectar = id == Lanes.SPILL_ROW;
        // at a wall the last balls may still bounce in front of the intake
        boolean wall = (id == Lanes.GARDEN || id == Lanes.SPILL_ROW) && !retried;
        boolean bounce = wall && insideS < WALL_DWELL_S;
        if (wall && arrived && !bounce && !full && snap.tS < RETRY_UNTIL_S) {
            retried = true; // one was missed: back off once and take it again
            enter(P_LEG);
            return;
        }
        if (arrived && !bounce || full) {
            spillAboard = id == Lanes.SPILL_ROW;
            rowAboard = true;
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
        if (task.kind == TaskKind.FLOWER_PULL && sup.countKnown && sup.heldCount > 0 && !shovelLeft
                && (sup.shovel == SuperState.Shovel.STOW || sup.shovel == SuperState.Shovel.SWEEP_OUT)) {
            hold(goal);
            finish(Status.FAILED); // the pull refuses a robot with a ball aboard
            return;
        }
        if (phase == P_LEG) {
            // the dock lines up by itself, so the leg hands over without settling; a shovel already out hands over sooner
            if (!undocking && legPlanned && cornerIdx >= cornerCount && sup.countKnown && sup.heldCount == 0
                    && task.kind == TaskKind.FLOWER_PULL) {
                req.shovel = Requests.ShovelAsk.READY; // it swings out on the way, past the corners: in the lane it would reach the partner
            }
            if (sup.shovel == SuperState.Shovel.SWEEP_OUT
                    && dist(PlanField.preX(f), PlanField.preY(f)) < READY_NEAR_M
                    || leg(goal, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f), 1.0, TOL_M)
                    || status == Status.RUNNING && distToGoal < PASS_TOL_M) {
                enter(P_ACT);
                heldAtStart = sup.heldCount;
            }
            if (phase == P_LEG) {
                return;
            }
        }
        if (undocking) {
            dockEnd(sup, req, goal);
            return;
        }
        if (req.webcamDead && !req.sweepClearByDriver && sup.shovel == SuperState.Shovel.STOW) {
            driveIn(f, sup, req, goal);
            return;
        }
        boolean shots = dockShot() && (sup.shovel == SuperState.Shovel.DRAIN || sup.shovel == SuperState.Shovel.HOLD);
        boolean early = sup.shovel == SuperState.Shovel.STOW || sup.shovel == SuperState.Shovel.SWEEP_OUT;
        boolean purge = early && task.kind == TaskKind.FLOWER_PULL && sup.countKnown && sup.heldCount == 0
                && sup.pocketRight != SuperState.Pocket.EMPTY && purgeS < POCKET_PURGE_S;
        if (purge) {
            // a floor pickup may have left a ball in the corner pocket: push it out while the dock lines up
            purgeS += lastDt;
            req.ask(Goal.GENTLE_REVERSE, Requests.Source.AUTO);
            if (sup.shovel == SuperState.Shovel.SWEEP_OUT) {
                req.shovel = Requests.ShovelAsk.READY;
            }
        } else if (shots) {
            // each ball goes as soon as it is staged, while the rest still drain
            req.fireMode = FireMode.AUTO_SCORE;
            req.ask(Goal.SCORE, Requests.Source.AUTO);
            req.fireAsked = true;
        } else {
            req.ask(Goal.FLOWER, Requests.Source.AUTO);
        }
        double limit = cfg.flowerPullS * cfg.timeP90Factor + PULL_PAD_S;
        if (shots) {
            req.shovel = fired < RuleGuards.MAX_CONTROL && phaseS <= limit ? Requests.ShovelAsk.PULL_AND_SHOOT
                    : Requests.ShovelAsk.READY;
        } else if (task.kind == TaskKind.FLOWER_PULL && phaseS <= limit && !purge) {
            req.shovel = Requests.ShovelAsk.FLOWER_PULL;
        }
        // the drive step docks on a MODE_POSE goal tagged with the task kind
        out(goal, PlanField.dockX(f), PlanField.dockY(f), PlanField.dockH(f));
        goal.mode = DriveGoal.MODE_POSE;
        goal.speedCap = 0.5;
        goal.tolM = TOL_M;
        goal.tolRad = TOL_RAD;
        distToGoal = dist(PlanField.dockX(f), PlanField.dockY(f));
        // from SWEEP_IN on the robot is clear of the FLOWER, so the next task starts while the shovel stows
        boolean out = sup.shovel != SuperState.Shovel.STOW && sup.shovel != SuperState.Shovel.GATE
                && sup.shovel != SuperState.Shovel.SWEEP_IN;
shovelLeft |= out;
        boolean back = shovelLeft && !out;
        // past the limit the pull is no longer asked: the robot still backs off and stows before the next task
        if (back || phaseS > limit && !out || phaseS > limit + PULL_PAD_S || sup.shovel == SuperState.Shovel.FAULT) {
            finish(sup.heldCount > heldAtStart || back ? Status.SUCCEEDED : Status.FAILED);
        }
    }

    /**
     * With a dead webcam: up to the FLOWER with the intake on, and back, until our own track proves the shovel's spot empty.
     * A ball in the way comes aboard; one only pushed ahead would bounce off the FLOWER and roll back under the shovel.
     */
    private void driveIn(int f, SuperState sup, Requests req, DriveGoal goal) {
        phaseS = 0.0;
        driveInS += lastDt;
        if (sup.heldCount > heldAtStart) {
            finish(Status.FAILED); // score it first, the pull needs an empty robot
            return;
        }
        double x = drovenIn ? PlanField.preX(f) : PlanField.dockX(f);
        double y = drovenIn ? PlanField.preY(f) : PlanField.dockY(f);
        pose(goal, x, y, PlanField.dockH(f), 0.5, TOL_M);
        goal.taskKind = TaskKind.COLLECT_SEEN.ordinal(); // not the dock: that one swings the shovel out
        if (!atDock && !drovenIn && (dist(x, y) < TOL_M || driveInS > DRIVE_IN_S)) {
            atDock = true;
            driveInS = 0.0;
        }
        if (atDock && driveInS > TAKE_IN_S) {
            req.ask(Goal.GENTLE_REVERSE, Requests.Source.AUTO); // the corner pocket must be known empty
            if (sup.pocketRight == SuperState.Pocket.EMPTY && driveInS > TAKE_IN_S + 0.1 || driveInS > DRIVE_IN_S) {
                atDock = false;
                drovenIn = true;
                driveInS = 0.0;
            }
        } else if (!drovenIn) {
            if (!atDock) { // there the intake runs on by itself to clear its throat
                req.ask(Goal.COLLECT, Requests.Source.AUTO);
            }
        } else if (dist(x, y) < TOL_M || driveInS > DRIVE_IN_S) {
            finish(Status.FAILED); // no proof: leave this FLOWER
        }
    }

    /** The pose is a good shot of the up CELL (the other one while it swings). */
    private boolean dockShot() {
        return snap != null && PlanField.shotQuality(rx, ry, rh,
                snap.midTip ? !snap.ourUpIsAudience : snap.ourUpIsAudience) >= 1.0;
    }

    /** The drain is over: fire what is left from the dock, then hand over. The next leg backs out with the shovel out. */
    private void dockEnd(SuperState sup, Requests req, DriveGoal goal) {
        hold(goal);
        // READY also keeps the lift down and the shovel where it is for the last loop
        req.shovel = Requests.ShovelAsk.READY;
        if (sub == 0) {
            sub = 1;
            emptyS = 0.0;
            sinceFireS = 0.0;
        }
        rowAboard = fired < RuleGuards.MAX_CONTROL; // the stack may be counted short
        if (!dockShot() || cellDone || emptied(sup) || sinceFireS >= DOCK_SHOT_GAP_S) {
            finish(Status.SUCCEEDED);
            return;
        }
        req.fireMode = FireMode.AUTO_SCORE;
        req.ask(Goal.SCORE, Requests.Source.AUTO);
        req.fireAsked = true;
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
        double limit = task.durationS > 0.0 ? task.durationS : cfg.tipConfirmS;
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
        if (snap != null && PartnerModel.hasDropRow(snap.partnerPreset) && Math.min(ry, y) < PARTNER_LOW_M
                && Math.max(ry, y) > PARTNER_HIGH_M) {
            // a standing partner fills the red-wall side: up or down the lane between it and the HIVE
            cornerCount = 2;
            corners[0] = y > ry && rx < DetourLegTimes.C_X ? DetourLegTimes.C_X - 0.08 : DetourLegTimes.C_X; // it swings wide
            corners[1] = Math.max(DetourLegTimes.C_AUD_Y, Math.min(DetourLegTimes.C_REAR_Y, ry));
            corners[2] = DetourLegTimes.C_X;
            corners[3] = Math.max(DetourLegTimes.C_AUD_Y, Math.min(DetourLegTimes.C_REAR_Y, y));
        }
        laneDown = cornerCount == 2 && corners[1] > corners[3] && snap != null && PartnerModel.hasDropRow(snap.partnerPreset)
                && StrictMath.abs(FieldFrames.wrapRad(rh - StrictMath.PI / 2.0)) < 0.5;
        cornerIdx = 0;
        legCap = cap;
legTimeoutS = TIMEOUT_FACTOR * (dist(x, y) / (FULL_MPS * 0.8) + 0.5) + TIMEOUT_PAD_S;
        legPlanned = true;
        stallX = rx;
        stallY = ry;
        stallS = 0.0;
    }

    /** Drives to (x, y, h) through the corners; true once settled there. Past its timeout the task ends FAILED. */
    private boolean leg(DriveGoal goal, double x, double y, double h, double cap, double tol) {
        if (undocking) {
            // the shovel is still under the FLOWER: straight out at full speed, until it may swing in on the way
            if (Double.isNaN(undockX)) {
                undockX = rx - UNDOCK_M * StrictMath.cos(rh);
                undockY = ry - UNDOCK_M * StrictMath.sin(rh);
                undockH = rh;
            }
            pose(goal, undockX, undockY, undockH, cap, tol);
            distToGoal = dist(x, y);
            insideS = 0.0;
            return false;
        }
        if (!legPlanned) {
            planLeg(x, y, h, cap);
        }
        if (!placed || dist(stallX, stallY) > STALL_M) {
            stallX = rx;
            stallY = ry;
            stallS = 0.0;
        } else {
            stallS += lastDt;
        }
        if (phaseS > legTimeoutS || stallS > STALL_S && dist(x, y) > PASS_TOL_M) {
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
            if (cornerIdx > 0 && PlanField.segmentHitsKeepOut(rx, ry, cx, cy)) {
                cx = DetourLegTimes.C_X; // it ran wide: back into the lane first, or the HIVE slide holds it there
                cy = ry;
            }
            // down past the partner nose up: turning beside it, a corner of the robot would reach it
            out(goal, cx, cy, laneDown && ry > PARTNER_LOW_M - TURN_BELOW_M ? StrictMath.PI / 2.0 : h);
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
    private boolean laneDown;
    /** The sweep into a wall was driven again. */
    private boolean retried;
    private boolean placed;
    private double stallX;
    private double stallY;
    private double stallS;
    private double emptyS;
    private boolean rowAboard;
    private boolean spillAboard;
    private double readyS;
    /** READY reached INSERT once in this task (the measured pose is noisy). */
    private boolean shovelOut;
    private double purgeS;
    private boolean undocking;
    private boolean cellDone;
    private boolean nextCellHere;
    private double undockX = Double.NaN;
    private double undockY;
    private double undockH;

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
