package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The AUTONOMOUS mode's default {@link TaskExecution}: SHOOT, the COLLECT kinds, FLOWER_PULL (the drive to its staging
 * point), PARK, SCAN, and short holds (YIELD, WAIT_FOR_TIP, HIDE); any other kind fails at once. A task past its time box fails, except PARK, which holds until the
 * forced park takes over. SHOOT asks for fire all the way: the fire gate decides when.
 */
public final class BasicTaskExecution implements TaskExecution {
    /** Empty this long ends a SHOOT (s). */
    public static final double EMPTY_S = 0.5;
    /** The speed cap of every path drive; the acceleration caps and the avoider still hold. */
    public static final double DRIVE_CAP = 1.0;
    /** The capture drive's speed cap (fraction of full). */
    public static final double CAPTURE_CAP = 0.6;
    /** The park's straight-in speed cap. */
    public static final double PARK_CAP = 0.5;
    /** The park's staging point counts as reached this close (m). */
    public static final double PARK_STAGE_TOL_M = 0.10;
    /** At the approach pose within this (m) the capture drive starts. */
    public static final double APPROACH_TOL_M = 0.08;
    /** The capture drive may start this far before the approach pose (m), while drifting across slower than this. */
    public static final double LINE_M = 0.6;
    public static final double LINE_ACROSS_MPS = 0.15;
    /** This far past the approach pose the front is still behind the ball (m). */
    public static final double PAST_M = 0.20;
    /** Nose to a wall this far past the approach pose, the next ball beside us needs no new approach (m). */
    public static final double BESIDE_M = 0.40;
    /** A task with no deadline gets this time box (s). */
    public static final double DEFAULT_BOX_S = 10.0;
    /** The capture drive's own time box (s). */
    public static final double CAPTURE_BOX_S = 2.5;

    /** A capture drive standing still after this long has missed the ball (s, m/s). */
    public static final double CAPTURE_STOP_S = 0.8;
    public static final double CAPTURE_STOP_MPS = 0.05;

    /** With this many aboard the capture drive goes slower: S1 sees a ball only 0.19 m in, and two more fit before it. */
    static final int SLOW_HELD = Integer.getInteger("slowHeld", 2);
    static final double SLOW_CAP = Double.parseDouble(System.getProperty("slowCap", "0.6"));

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
        shootH = Double.NaN;
        capturing = false;
        staged = false;
        emptySinceS = Double.NaN;
        hereX = Double.NaN;
        hereFailed = false;
        hereS = Double.NaN;
        lostS = Double.NaN;
        ghostS = Double.NaN;
        blindS = Double.NaN;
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
                if (wallFix(in, s, held, tS, goal)) {
                    break;
                }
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
            case FLOWER_PULL:
                // AutonomousTeleOp pulls from here with the FLOWER assist
                if (held == 0 && s.sup.countKnown && s.sup.pocketRight != SuperState.Pocket.EMPTY) {
                    // a floor pickup may have left a ball in the corner pocket: push it out on the way
                    req.ask(Goal.GENTLE_REVERSE, Requests.Source.ASSIST);
                }
                to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, task.headingRad);
                goal.tolM = APPROACH_TOL_M;
                goal.tolRad = 0.1;
                goal.speedCap = DRIVE_CAP;
                if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) <= STAGE_TOL_M
                        && Math.abs(FieldFrames.wrapRad(task.headingRad - s.headingRad)) < 0.2) {
                    status = Status.SUCCEEDED;
                }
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

    /** At a FLOWER's staging point within this (m). */
    public static final double STAGE_TOL_M = 0.12;
    /** SCAN swings the camera this far to either side (rad), one swing there and back in this time (s). */
    public static final double SWEEP_RAD = 0.9;
    public static final double SWEEP_S = 4.0;

    /**
     * Drives to the look point nose first with the camera swinging to both sides, slowly enough for usable frames. It ends
     * every half second, so a ball that comes into view is planned at once; the swing runs on over the next SCAN.
     */
    private void scan(RobotState s, double tS, DriveGoal goal) {
        double d = StrictMath.hypot(task.xM - s.xM, task.yM - s.yM);
        if (d < APPROACH_TOL_M) {
            to(goal, DriveGoal.MODE_HOLD, s.xM, s.yM, s.headingRad);
        } else {
            double nose = d > 0.6 ? StrictMath.atan2(task.yM - s.yM, task.xM - s.xM) : task.headingRad;
            to(goal, DriveGoal.MODE_PATH, task.xM, task.yM,
                    FieldFrames.wrapRad(nose + SWEEP_RAD * StrictMath.sin(tS * 2.0 * Math.PI / SWEEP_S)));
            goal.tolM = APPROACH_TOL_M;
            goal.tolRad = 0.15;
            goal.speedCap = DRIVE_CAP;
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

    static final boolean KEEP_HEADING = !"false".equals(System.getProperty("keepH"));
    private double shootH = Double.NaN;

    /** The turret does the aiming: the robot keeps the heading it starts the leg with, squared to the walls. */
    private double shootHeading(RobotState s) {
        if (Double.isNaN(shootH)) {
            shootH = 0.5 * Math.PI * Math.rint(s.headingRad / (0.5 * Math.PI));
        }
        return shootH;
    }

    static final double ROLL_M = Double.parseDouble(System.getProperty("rollM", "1.0"));
    static final double ROLL_CAP = Double.parseDouble(System.getProperty("rollCap", "0.35"));

    static final double HERE_P = Double.parseDouble(System.getProperty("hereP", "0.80"));
    static final double HERE_S = Double.parseDouble(System.getProperty("hereS", "0.25"));
    /** No shot from the stop this long: drive on to the planned spot (s) [est]. */
    static final double HERE_GIVE_UP_S = 2.5;
    /** A shot this good may be taken on the way to the next ball. */
    static final double MOVE_P = 0.80;
    /** The shot from the moving robot is gone this long: plan again (s) [est]. */
    static final double MOVE_LOST_S = 0.3;
    private double lostS = Double.NaN;
    /** Standing without a tag fix this long ends a SHOOT (s) [est]. */
    static final double BLIND_GIVE_UP_S = 1.0;
    private double blindS = Double.NaN;

    /** Shoots while driving slowly toward the next ball's approach pose; ends early when the shot is lost. */
    private void shootOnTheMove(RobotState s, int held, double tS, DriveGoal goal) {
        to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, task.headingRad);
        goal.speedCap = ROLL_CAP;
        if (held == 0) {
            goal.speedCap = DRIVE_CAP;
            return;
        }
        if (Double.isNaN(hereS) || held < hereHeld) {
            hereHeld = held;
            hereS = tS;
        }
        if (s.shot.feasible && s.shot.pMake >= MOVE_P) {
            lostS = Double.NaN;
        } else if (Double.isNaN(lostS)) {
            lostS = tS;
        } else if (tS - lostS > MOVE_LOST_S) {
            status = Status.SUCCEEDED;
        }
        if (tS - hereS > HERE_GIVE_UP_S) {
            status = Status.FAILED;
        }
    }

    private double hereX = Double.NaN;
    private double hereY;
    private double hereH;
    private double hereS;
    private int hereHeld;
    private boolean hereFailed;

    /** From the first good shot on it rolls toward the next pickup, and stops where the shot is about to get lost. */
    private static final boolean ROLL_ON = !"false".equals(System.getProperty("rollOn"));
    private boolean rollOn;
    /** No ball at the gate this long, with a good shot and the count over 0 (s) [est]. Between two balls it is 0.3 to 0.5. */
    static final double GHOST_S = 0.6;
    private static final boolean GHOST_GO = !"false".equals(System.getProperty("ghostGo"));
    private double ghostS = Double.NaN;

    /** Stops and shoots at the first place with a good shot, so a pickup spot that can score needs no drive. */
    private boolean shootHere(RobotState s, int held, double tS) {
        if (Double.isNaN(hereX) && !hereFailed && held > 0 && s.shot.feasible && s.shot.pMake >= HERE_P
                && !s.fire.isBlocked(FireReason.NO_RECENT_FIX)) {
            hereX = s.xM + HERE_S * s.vxMPerS;
            hereY = s.yM + HERE_S * s.vyMPerS;
            hereH = s.headingRad;
            hereS = tS;
            hereHeld = held;
            rollOn = ROLL_ON && !Double.isNaN(task.nextXM);
        }
        if (Double.isNaN(hereX)) {
            return false;
        }
        if (held < hereHeld || s.shot.nextCell && s.shot.feasible) {
            hereHeld = held; // or the turret is on the CELL that comes up next: worth the wait
            hereS = tS;
        } else if (tS - hereS > HERE_GIVE_UP_S) {
            hereX = Double.NaN;
            hereFailed = true;
            return false;
        }
        return true;
    }

    /** The rear and left lasers' gaps to the walls at the corner spot (m): inside both clean ranges, clear of the bumps. */
    static final double WALL_REAR_M = 0.15;
    static final double WALL_LEFT_M = 0.12;
    /** The corner has done its work below this position sigma (m), and is given up after this long there (s) [est]. */
    static final double WALL_SIGMA_M = 0.025;
    static final double WALL_WAIT_S = 3.0;
    private boolean toWall;
    private double atWallS = Double.NaN;
    private final double[] corner = new double[3];

    /**
     * With a dead Limelight, a pose too uncertain for a shot is fixed in the corner behind our LOADING ZONE, where the rear
     * and the left laser each read a wall. True while it drives or waits there.
     */
    private boolean wallFix(Inputs in, RobotState s, int held, double tS, DriveGoal goal) {
        if (in.limelight.connected || held == 0) {
            toWall = false;
        } else if (!toWall) {
            toWall = s.fire.isBlocked(FireReason.NO_RECENT_FIX);
            atWallS = Double.NaN;
        } else if (s.loc.positionSigmaM() <= WALL_SIGMA_M || tS - atWallS > WALL_WAIT_S) {
            toWall = false;
        }
        if (!toWall) {
            return false;
        }
        double inset = FieldConfig.FIELD_RAIL_INSET_M;
        corner[0] = inset + WALL_REAR_M - QbConfig.WallSensors.REAR_LENS_X_M;
        corner[1] = FieldFrames.SIZE_M - inset - WALL_LEFT_M - QbConfig.WallSensors.LEFT_LENS_Y_M;
        corner[2] = 0.0;
        if (in.match.alliance == Alliance.BLUE) {
            FieldFrames.flip(corner[0], corner[1], corner[2], corner);
        }
        to(goal, DriveGoal.MODE_PATH, corner[0], corner[1], corner[2]);
        goal.tolM = 0.03;
        goal.tolRad = 0.05;
        goal.speedCap = DRIVE_CAP;
        if (Double.isNaN(atWallS) && StrictMath.hypot(corner[0] - s.xM, corner[1] - s.yM) < 0.10) {
            atWallS = tS;
        }
        return true;
    }
    /** The mean speed of a short leg, for the time to get there (m/s) [est]. */
    static final double AHEAD_MPS = 1.0;
    /** This close to the spot, or slower than this, the robot brakes to its stop; it rolls on for its speed times STOP_S [est]. */
    static final double STOP_NEAR_M = 0.15;
    static final double STOP_SLOW_MPS = 0.3;
    static final double STOP_S = 0.1;

    private void shoot(RobotState s, int held, double tS, Requests req, DriveGoal goal) {
        boolean here = !task.onTheMove && shootHere(s, held, tS);
        if (s.shot.feasible && s.shot.pMake >= MOVE_P || s.shot.nextCell) {
            lostS = Double.NaN;
        } else if (Double.isNaN(lostS)) {
            lostS = tS;
        }
        if (here && rollOn && tS - lostS > MOVE_LOST_S) {
            rollOn = false; // the shot is going: stand here
            hereX = s.xM;
            hereY = s.yM;
        }
        // the count says a ball, but none comes to the gate: drive on while the indexer finds out
        if (held == 0 || !s.fire.isBlocked(FireReason.NO_BALL_STAGED)) {
            ghostS = Double.NaN;
        } else if (Double.isNaN(ghostS)) {
            ghostS = tS;
        }
        boolean ghost = GHOST_GO && here && !Double.isNaN(task.nextXM) && tS - ghostS > GHOST_S;
        if (here && (rollOn || ghost)) {
            to(goal, DriveGoal.MODE_PATH, task.nextXM, task.nextYM, hereH);
        } else if (here) {
            to(goal, DriveGoal.MODE_POSE, hereX, hereY, hereH);
        } else {
            to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, KEEP_HEADING ? shootHeading(s) : task.headingRad);
        }
        if (!task.onTheMove && !(here && rollOn) && !ghost && held > 0) {
            req.ahead = true;
            req.aheadXM = goal.goalXM;
            req.aheadYM = goal.goalYM;
            req.aheadHeadingRad = goal.goalHeadingRad;
            req.aheadS = StrictMath.hypot(goal.goalXM - s.xM, goal.goalYM - s.yM) / AHEAD_MPS;
            if (here || req.aheadS * AHEAD_MPS < STOP_NEAR_M) {
                req.aheadStop = true;
                if (StrictMath.hypot(s.vxMPerS, s.vyMPerS) < STOP_SLOW_MPS) {
                    // the last of the braking: it stops here, not exactly on the goal
                    req.aheadXM = s.xM + STOP_S * s.vxMPerS;
                    req.aheadYM = s.yM + STOP_S * s.vyMPerS;
                }
            }
        }
        goal.tolM = 0.05;
        goal.tolRad = 0.1;
        // the last stretch to the spot is driven slowly enough to shoot on the move
        boolean roll = !here && ROLL_M > 0.0 && s.shot.feasible && held > 0
                && StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) < ROLL_M;
        goal.speedCap = (roll || here && rollOn && held > 0) && !ghost ? ROLL_CAP : DRIVE_CAP;
        if (task.onTheMove) {
            shootOnTheMove(s, held, tS, goal);
        }
        req.fireAsked = true;
        req.fireMode = FireMode.AUTO_SCORE;
        req.ask(Goal.SCORE, Requests.Source.ASSIST);
        boolean blind = held > 0 && s.fire.isBlocked(FireReason.NO_RECENT_FIX)
                && StrictMath.hypot(s.vxMPerS, s.vyMPerS) < CAPTURE_STOP_MPS;
        if (!blind) {
            blindS = Double.NaN;
        } else if (Double.isNaN(blindS)) {
            blindS = tS;
        } else if (tS - blindS > BLIND_GIVE_UP_S) {
            status = Status.FAILED; // standing still shows the same view: the planner goes to look from the other side
            return;
        }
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
            goal.speedCap = DRIVE_CAP;
            return;
        }
        to(goal, DriveGoal.MODE_POSE, task.xM, task.yM, task.headingRad);
        goal.tolM = 0.03;
        goal.speedCap = PARK_CAP;
    }

    private void collect(RobotState s, int held, double tS, Requests req, DriveGoal goal) {
        if (held >= startHeld + Math.max(1, task.count)) {
            status = Status.SUCCEEDED;
            return;
        }
        double ux = StrictMath.cos(task.headingRad);
        double uy = StrictMath.sin(task.headingRad);
        if (!capturing) {
            double behind = (task.xM - s.xM) * ux + (task.yM - s.yM) * uy;
            double off = Math.abs((task.yM - s.yM) * ux - (task.xM - s.xM) * uy);
            double headErr = Math.abs(FieldFrames.wrapRad(task.headingRad - s.headingRad));
            if (behind < 0.0 && behind >= -BESIDE_M && off < 4.0 * PAST_M && headErr < 0.2) {
                // past the approach pose, as after the last pickup at the same wall: slide onto the line, and back only
                // until the front clears the ball
                double back = Math.max(behind, -PAST_M);
                to(goal, DriveGoal.MODE_POSE, task.xM - back * ux, task.yM - back * uy, task.headingRad);
            } else {
                to(goal, DriveGoal.MODE_PATH, task.xM, task.yM, task.headingRad);
            }
            goal.tolM = 0.75 * APPROACH_TOL_M; // settled is inside the start window below
            goal.tolRad = 0.15;
            goal.speedCap = DRIVE_CAP;
            // The roller runs over the last half meter so a ball met early is taken too.
            if (StrictMath.hypot(task.xM - s.xM, task.yM - s.yM) < 0.5) {
                req.ask(Goal.COLLECT, Requests.Source.ASSIST);
            }
            // on the approach line and square to it: capture without stopping at the approach pose
            double across = Math.abs(s.vyMPerS * ux - s.vxMPerS * uy);
            if (behind >= -PAST_M - APPROACH_TOL_M && behind <= LINE_M && off <= APPROACH_TOL_M && across < LINE_ACROSS_MPS && headErr < 0.2) {
                capturing = true;
                phaseS = tS;
            }
            return;
        }
        double through = RulePlanner.APPROACH_M + RulePlanner.THROUGH_M - StaticKeepOuts.HALF_SIDE_M + task.laneM;
        to(goal, DriveGoal.MODE_POSE, task.xM + ux * through, task.yM + uy * through, task.headingRad);
        goal.tolM = 0.03;
        goal.tolRad = 0.1;
        goal.speedCap = held >= SLOW_HELD ? SLOW_CAP : CAPTURE_CAP;
        req.ask(Goal.COLLECT, Requests.Source.ASSIST);
        boolean stopped = tS - phaseS > CAPTURE_STOP_S && StrictMath.hypot(s.vxMPerS, s.vyMPerS) < CAPTURE_STOP_MPS;
        if (stopped || tS - phaseS > CAPTURE_BOX_S + task.laneM / RulePlanner.CHAIN_MPS) {
            status = held > startHeld ? Status.SUCCEEDED : Status.FAILED;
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
