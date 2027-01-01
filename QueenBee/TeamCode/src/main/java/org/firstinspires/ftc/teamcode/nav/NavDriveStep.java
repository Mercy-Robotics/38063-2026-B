package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The navigation drive step: turns this loop's {@link DriveGoal} into robot-frame powers that {@code TeleOpDrive}
 * applies through the avoidance filter and the caps. POSE drives {@link DriveToPose} with the HIVE detour. PATH follows
 * the newest {@link PathService} answer with a carrot, drives the detour until the first answer, and finishes with
 * {@code DriveToPose}. It asks a new path when a robot will cross it, when the avoider asks, or when the goal moves.
 * AUTO follows paths in {@code drive/PedroBridge} instead. Bounded work, no allocation per loop.
 */
public final class NavDriveStep implements TeleOpDrive.External {
    /** The chassis lags the command, so the path braking starts this much earlier (s) [est, sim]. */
    private static final double LAG_S = 0.3;
    /** Re-path when an obstacle crosses the path within this time. */
    private static final double REPATH_LOOKAHEAD_S = 1.5;
    /** Keep-out radius adds this many position sigmas. */
    private static final double OBSTACLE_SIGMA_K = 2.0;

    /** Inside this of the goal along the path, the finishing move takes over (m). */
    public static final double FINISH_M = 0.25;
    /** Carrot look-ahead along the path (m). */
    public static final double LOOKAHEAD_M = 0.30;
    /** Minimum time between re-paths (s). */
    public static final double REPATH_MIN_S = 0.5;
    /** The goal moved by more than this: a new path (m). */
    public static final double GOAL_MOVED_M = 0.10;
    /** The same for a pose goal, which needs no new path: under the smallest tolerance asked for. */
    static final double POSE_MOVED_M = 0.02;
    /** Tracks below this confidence are not obstacles. */
    public static final double MIN_TRACK_CONF = 0.3;
    /** The power of the way out from under a spill (G409). */
    private static final double SPILL_POWER = 0.9;
    /** The per-goal timeout of the finishing move (s). */
    public static final double POSE_TIMEOUT_S = 6.0;
    /** The acceleration-cap key: the autonomy always drives with the lift down. */
    private static final double LIFT_DOWN = 0.0;
    static final int MAX_SAMPLES = PathResult.MAX_SEGMENTS * KineticToPedro.SAMPLES + 1;

    private final AccelCaps caps;
    private final DriveToPose pose;
    private final PathService paths;
    private final PathRequest req = new PathRequest();
    private final PathResult polled = new PathResult();
    private final PathResult path = new PathResult();
    private final double[] sx = new double[MAX_SAMPLES];
    private final double[] sy = new double[MAX_SAMPLES];
    private final double[] sAlong = new double[MAX_SAMPLES];
    private int samples;
    private int nearest;
    private boolean havePath;
    private boolean active;
    private double fwd;
    private double left;
    private double turn;
    private double cap = 1.0;
    private double vCmd;
    private int mode = DriveGoal.MODE_NONE;
    private double goalX = Double.NaN;
    private double goalY = Double.NaN;
    private double goalH = Double.NaN;
    /** The finishing move's heading: a path goal may turn its heading on the way without a new path. */
    private double poseH = Double.NaN;
    private long seq;
    private double lastRepathS = Double.NEGATIVE_INFINITY;
    private boolean finishing;
    private long repaths;
    private SpillKeepOut spill;
    public NavDriveStep(TuningView view, PathService paths) {
        this.paths = paths;
        caps = new AccelCaps(view);
        pose = new DriveToPose(caps).useDetour(true);
    }

    /** Every later {@link #update} takes the robot out from under it when it would stop there. */
    public void keepOut(SpillKeepOut k) {
        spill = k;
    }

    /** Drops the goal and the path (a driver take-over). */
    public void reset() {
        active = false;
        mode = DriveGoal.MODE_NONE;
        havePath = false;
        finishing = false;
        goalX = Double.NaN;
        goalY = Double.NaN;
        goalH = Double.NaN;
        vCmd = 0.0;
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        pose.cancel();
    }

    /** One loop, after the goal was written. {@code lastAvoid}: the last avoidance result. */
    public void update(DriveGoal goal, RobotState s, WorldView world, AvoidResult lastAvoid, boolean red, double tS,
                       double dtS) {
        follow(goal, s, world, lastAvoid, red, tS, dtS);
        // PARK is exempt: its spots are out of the way, and a late park is not worth risking
        if (spill == null || goal.taskKind == TaskKind.PARK.ordinal() || !finite(s.xM) || !finite(s.yM)
                || !finite(s.headingRad)) {
            return;
        }
        int way = spill.wayOut(s.xM, s.yM, s.headingRad,
                goal.mode == DriveGoal.MODE_NONE || goal.mode == DriveGoal.MODE_HOLD, goal.goalXM, goal.goalYM);
        if (way != 0) {
            fwd = way * StrictMath.cos(s.headingRad) * SPILL_POWER;
            left = -way * StrictMath.sin(s.headingRad) * SPILL_POWER;
            cap = 1.0;
            active = true;
        }
    }

    private void follow(DriveGoal goal, RobotState s, WorldView world, AvoidResult lastAvoid, boolean red, double tS,
                        double dtS) {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        paths.setNow(tS);
        int m = goal.mode;
        if (m == DriveGoal.MODE_NONE || !finite(s.xM) || !finite(s.yM) || !finite(s.headingRad)) {
            if (mode != DriveGoal.MODE_NONE) {
                reset();
            }
            return;
        }
        active = true;
        cap = Math.max(0.0, Math.min(1.0, goal.speedCap));
        boolean moved = mode != m || !(StrictMath.hypot(goal.goalXM - goalX, goal.goalYM - goalY)
                < (m == DriveGoal.MODE_PATH ? GOAL_MOVED_M : POSE_MOVED_M))
                || m != DriveGoal.MODE_PATH && Math.abs(FieldFrames.wrapRad(goal.goalHeadingRad - goalH)) > 0.2;
        if (!moved && m == DriveGoal.MODE_PATH) {
            goalH = goal.goalHeadingRad;
        }
        if (moved) {
            mode = m;
            goalX = goal.goalXM;
            goalY = goal.goalYM;
            goalH = goal.goalHeadingRad;
            finishing = false;
            havePath = false;
            vCmd = 0.0;
            if (m == DriveGoal.MODE_PATH) {
                askPath(s, world, red, tS);
            }
        }
        if (moved || Math.abs(FieldFrames.wrapRad(goalH - poseH)) > 0.2) {
            poseH = goalH;
            pose.setGoal(goalX, goalY, goalH, Double.NaN, 0.0, Math.max(0.01, goal.tolM), Math.max(0.01, goal.tolRad),
                    POSE_TIMEOUT_S, 1.0);
        }
        if (m == DriveGoal.MODE_PATH) {
            followPath(s, world, lastAvoid, red, tS, dtS);
        } else if (m != DriveGoal.MODE_HOLD) {
            finish(s, dtS);
        }
    }

    private void finish(RobotState s, double dtS) {
        pose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, LIFT_DOWN, dtS);
        fwd = pose.forward();
        left = pose.left();
        turn = pose.turn();
    }

    private void followPath(RobotState s, WorldView world, AvoidResult lastAvoid, boolean red, double tS, double dtS) {
        if (paths.poll(polled) && polled.seq == seq && polled.valid) {
            path.copyFrom(polled);
            sample();
            havePath = true;
        }
        boolean wantRepath = lastAvoid != null && lastAvoid.repath;
        if (havePath && !finishing && !wantRepath) {
            wantRepath = crossed(s, world, tS);
        }
        if (wantRepath && tS - lastRepathS >= REPATH_MIN_S && !finishing) {
            askPath(s, world, red, tS);
            repaths++;
        }
        if (finishing || !havePath) {
            if (!finishing && StrictMath.hypot(goalX - s.xM, goalY - s.yM) <= FINISH_M) {
                finishing = true;
            }
            finish(s, dtS);
            return;
        }
        // the nearest sample, forward only
        int best = nearest;
        double bestD = Double.POSITIVE_INFINITY;
        int stop = Math.min(samples, nearest + KineticToPedro.SAMPLES * 2);
        for (int i = nearest; i < stop; i++) {
            double d = StrictMath.hypot(sx[i] - s.xM, sy[i] - s.yM);
            if (d < bestD) {
                bestD = d;
                best = i;
            }
        }
        nearest = best;
        double remaining = sAlong[samples - 1] - sAlong[best];
        if (remaining <= FINISH_M || StrictMath.hypot(goalX - s.xM, goalY - s.yM) <= FINISH_M) {
            finishing = true;
            finish(s, dtS);
            return;
        }
        int c = best;
        while (c < samples - 1 && sAlong[c] - sAlong[best] < LOOKAHEAD_M) {
            c++;
        }
        double ex = sx[c] - s.xM;
        double ey = sy[c] - s.yM;
        double d = StrictMath.hypot(ex, ey);
        double dirX = d > 1e-9 ? ex / d : 0.0;
        double dirY = d > 1e-9 ? ey / d : 0.0;
        double h = s.headingRad;
        double co = StrictMath.cos(h);
        double sn = StrictMath.sin(h);
        double rdx = dirX * co + dirY * sn;
        double rdy = -dirX * sn + dirY * co;
        double a = caps.alongRobot(LIFT_DOWN, rdx, rdy);
        double vFull = AccelCaps.FULL_POWER_SPEED_MPS;
        double vProfile = Math.min(vFull,
                a * (StrictMath.sqrt(LAG_S * LAG_S + 2.0 * remaining / a) - LAG_S)); // brakes early for the chassis lag
        double vToward = s.vxMPerS * dirX + s.vyMPerS * dirY;
        if (!(vCmd > 0.0)) {
            vCmd = Math.max(0.0, Math.min(vFull, finite(vToward) ? vToward : 0.0));
        }
        vCmd = Math.min(vProfile, vCmd + a * Math.max(0.0, dtS));
        double power = Math.max(DriveToPose.KS_POWER, vCmd / vFull);
        fwd = rdx * power;
        left = rdy * power;
        double headErr = FieldFrames.wrapRad(goalH - h);
        turn = Math.max(-DriveToPose.MAX_TURN, Math.min(DriveToPose.MAX_TURN, DriveToPose.KP_HEADING * headErr));
    }

    /** Samples the current path into the fixed arrays with the cumulative length. */
    private void sample() {
        samples = 0;
        nearest = 0;
        for (int sg = 0; sg < path.segmentCount; sg++) {
            for (int i = sg == 0 ? 0 : 1; i <= KineticToPedro.SAMPLES; i++) {
                double t = (double) i / KineticToPedro.SAMPLES;
                double x = KineticToPedro.x(path, sg, t);
                double y = KineticToPedro.y(path, sg, t);
                sAlong[samples] = samples == 0 ? 0.0
                        : sAlong[samples - 1] + StrictMath.hypot(x - sx[samples - 1], y - sy[samples - 1]);
                sx[samples] = x;
                sy[samples] = y;
                samples++;
            }
        }
        if (samples == 0) {
            havePath = false;
        }
    }

    /** A robot's predicted keep-out circle crosses the path within the look-ahead of travel. */
    private boolean crossed(RobotState s, WorldView world, double tS) {
        double speed = Math.max(0.3, StrictMath.hypot(s.vxMPerS, s.vyMPerS));
        double horizonM = speed * REPATH_LOOKAHEAD_S;
        int n = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
        for (int r = 0; r < n; r++) {
            if (!(world.robotConf(r) >= MIN_TRACK_CONF)) {
                continue;
            }
            double rad = keepOutM(world, r);
            for (int i = nearest; i < samples && sAlong[i] - sAlong[nearest] <= horizonM; i++) {
                double tAhead = (sAlong[i] - sAlong[nearest]) / speed;
                double px = world.robotXM(r) + world.robotVxMps(r) * tAhead;
                double py = world.robotYM(r) + world.robotVyMps(r) * tAhead;
                if (StrictMath.hypot(sx[i] - px, sy[i] - py) < rad) {
                    return true;
                }
            }
        }
        return false;
    }

    private static double keepOutM(WorldView w, int r) {
        double sigma = w.robotSigmaM(r);
        return w.robotRadiusM(r) + StaticKeepOuts.HALF_SIDE_M
                + OBSTACLE_SIGMA_K * (finite(sigma) && sigma > 0.0 ? sigma : 0.0);
    }

    /** Posts a path request from the pose to the goal with the robots as circles. */
    private void askPath(RobotState s, WorldView world, boolean red, double tS) {
        req.clear();
        req.seq = ++seq;
        req.startXM = s.xM;
        req.startYM = s.yM;
        req.startHeadingRad = s.headingRad;
        req.startVxMps = finite(s.vxMPerS) ? s.vxMPerS : 0.0;
        req.startVyMps = finite(s.vyMPerS) ? s.vyMPerS : 0.0;
        req.goalXM = goalX;
        req.goalYM = goalY;
        req.goalHeadingRad = goalH;
        req.red = red;
        int n = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
        int k = 0;
        for (int r = 0; r < n && k < PathRequest.MAX_OBSTACLES; r++) {
            if (!(world.robotConf(r) >= MIN_TRACK_CONF)) {
                continue;
            }
            req.obstacleX[k] = world.robotXM(r);
            req.obstacleY[k] = world.robotYM(r);
            req.obstacleR[k] = keepOutM(world, r);
            req.obstacleToS[k] = tS + 2.0 * REPATH_LOOKAHEAD_S;
            k++;
        }
        req.obstacleCount = k;
        lastRepathS = tS;
        paths.request(req);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    @Override
    public boolean active() {
        return active;
    }

    @Override
    public double forward() {
        return fwd;
    }

    @Override
    public double left() {
        return left;
    }

    @Override
    public double turn() {
        return turn;
    }

    @Override
    public double speedCap() {
        return cap;
    }

    public long repaths() {
        return repaths;
    }

    /** The path being followed. */
    public PathResult path() {
        return path;
    }
}
