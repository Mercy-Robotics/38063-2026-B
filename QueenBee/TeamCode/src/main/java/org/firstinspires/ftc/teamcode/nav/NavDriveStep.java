package org.firstinspires.ftc.teamcode.nav;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The navigation drive step (AUTONOMY.md 3, 7, and 8): executes this loop's {@link DriveGoal} as robot-frame powers
 * that {@code teleop/TeleOpDrive} applies (it is that step's {@link TeleOpDrive.External}), after the forced park and
 * the held assists and before the sticks; the drive then passes the {@code LocalAvoider} and the caps on its way to the
 * wheels.
 * <ul>
 *   <li><b>HOLD</b>: zero powers (brake).</li>
 *   <li><b>POSE</b>: {@link DriveToPose} with the HIVE detour (the finishing move).</li>
 *   <li><b>PATH</b>: asks the {@link PathPlanner} for a path ({@link PathRequest} with the robot tracks as time-windowed
 *   circles: radius = track + our half side + {@code Nav.OBSTACLE_SIGMA_K} sigma), follows the newest answer with a
 *   carrot on the sampled curve and the same distance profile as {@code DriveToPose}, and finishes with
 *   {@code DriveToPose} inside {@link #FINISH_M}. Until the first answer it drives the detour. A re-path is asked when a
 *   track's predicted circle crosses the path within {@code Nav.REPATH_LOOKAHEAD_S} of travel, when the avoider asks
 *   ({@link AvoidResult#repath}), or when the goal moves; at most one per {@link #REPATH_MIN_S}.</li>
 * </ul>
 * This lives in {@code nav/} rather than {@code drive/}: {@code drive} is pure and may not import {@code nav}. In TeleOp
 * the path is followed here, not by {@code drive/PedroBridge}: the bridge is AUTO's (it writes the wheels itself, past
 * the avoidance filter). Fixed arrays, no allocation per loop; bounded work (3 tracks by at most 129 path samples).
 */
public final class NavDriveStep implements TeleOpDrive.External {
    /** Inside this of the goal along the path, the finishing move takes over (m). */
    public static final double FINISH_M = 0.25;
    /** Carrot look-ahead along the path (m) [TUNE]. */
    public static final double LOOKAHEAD_M = 0.30;
    /** Minimum time between re-paths (s). */
    public static final double REPATH_MIN_S = 0.5;
    /** The goal moved by more than this: a new path (m). */
    public static final double GOAL_MOVED_M = 0.10;
    /** Tracks below this confidence are not obstacles. */
    public static final double MIN_TRACK_CONF = 0.3;
    /** The per-goal timeout of the finishing move (s). */
    public static final double POSE_TIMEOUT_S = 6.0;
    static final int MAX_SAMPLES = PathResult.MAX_SEGMENTS * KineticToPedro.SAMPLES + 1;

    private final TuningView view;
    private final int slotLook;
    private final int slotSigmaK;
    private final int slotFull;
    private final AccelCaps caps;
    private final DriveToPose pose;
    private final PathPlanner paths;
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
    private boolean done;
    private double fwd;
    private double left;
    private double turn;
    private double cap = 1.0;
    private double vCmd;
    private int mode = DriveGoal.MODE_NONE;
    private double goalX = Double.NaN;
    private double goalY = Double.NaN;
    private double goalH = Double.NaN;
    private long seq;
    private double lastRepathS = Double.NEGATIVE_INFINITY;
    private boolean finishing;
    private long repaths;
    private long pathsUsed;

    /**
     * {@code view}: the tuning view (null: the defaults); {@code paths}: the path planner ({@link PathService} on the
     * robot). Setup only.
     */
    public NavDriveStep(TuningView view, PathPlanner paths) {
        this.view = view;
        this.paths = paths;
        slotLook = view == null ? -1 : view.slotOf("Nav.REPATH_LOOKAHEAD_S", 0);
        slotSigmaK = view == null ? -1 : view.slotOf("Nav.OBSTACLE_SIGMA_K", 0);
        slotFull = view == null ? -1 : view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
        caps = new AccelCaps(view);
        pose = new DriveToPose(caps, view).useDetour(true);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** No goal: inactive, the path dropped (a new OpMode, a driver take-over). */
    public void reset() {
        active = false;
        done = false;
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

    /**
     * One loop (step 7, after the goal was written): this loop's powers for {@code goal} from the pose, the world's
     * tracks, and the last avoidance result ({@code lastAvoid}; null: none). {@code red}: our alliance.
     */
    public void update(DriveGoal goal, RobotState s, WorldView world, AvoidResult lastAvoid, boolean red, double tS,
                       double dtS) {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        if (paths instanceof PathService) {
            ((PathService) paths).setNow(tS);
        }
        int m = goal.mode;
        if (m == DriveGoal.MODE_NONE || !finite(s.xM) || !finite(s.yM) || !finite(s.headingRad)) {
            if (mode != DriveGoal.MODE_NONE) {
                reset();
            }
            return;
        }
        active = true;
        cap = Math.max(0.0, Math.min(1.0, goal.speedCap));
        boolean moved = mode != m || !(StrictMath.hypot(goal.goalXM - goalX, goal.goalYM - goalY) < GOAL_MOVED_M)
                || Math.abs(FieldFrames.wrapRad(goal.goalHeadingRad - goalH)) > 0.2;
        if (moved) {
            mode = m;
            goalX = goal.goalXM;
            goalY = goal.goalYM;
            goalH = goal.goalHeadingRad;
            done = false;
            finishing = false;
            havePath = false;
            vCmd = 0.0;
            pose.setGoal(goalX, goalY, goalH, Double.NaN, 0.0, Math.max(0.01, goal.tolM), Math.max(0.01, goal.tolRad),
                    POSE_TIMEOUT_S, 1.0);
            if (m == DriveGoal.MODE_PATH) {
                askPath(s, world, red, goal.liftUp, tS);
            }
        }
        double key = goal.liftUp ? 1.0 : 0.0;
        switch (m) {
            case DriveGoal.MODE_HOLD:
                done = true;
                break;
            case DriveGoal.MODE_PATH:
                followPath(goal, s, world, lastAvoid, red, key, tS, dtS);
                break;
            default:
                finish(s, key, dtS);
                break;
        }
    }

    private void finish(RobotState s, double key, double dtS) {
        pose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, key, dtS);
        fwd = pose.forward();
        left = pose.left();
        turn = pose.turn();
        done = pose.done();
    }

    private void followPath(DriveGoal goal, RobotState s, WorldView world, AvoidResult lastAvoid, boolean red,
                            double key, double tS, double dtS) {
        if (paths.poll(polled) && polled.seq == seq && polled.valid) {
            path.copyFrom(polled);
            sample();
            havePath = true;
            pathsUsed++;
        }
        boolean wantRepath = lastAvoid != null && lastAvoid.repath;
        if (havePath && !finishing && !wantRepath) {
            wantRepath = crossed(s, world, tS);
        }
        if (wantRepath && tS - lastRepathS >= REPATH_MIN_S && !finishing) {
            askPath(s, world, red, goal.liftUp, tS);
            repaths++;
        }
        if (finishing || !havePath) {
            if (!finishing && StrictMath.hypot(goalX - s.xM, goalY - s.yM) <= FINISH_M) {
                finishing = true;
            }
            finish(s, key, dtS);
            return;
        }
        // nearest sample, forward only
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
            finish(s, key, dtS);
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
        double a = caps.alongRobot(key, rdx, rdy);
        double vFull = tuned(slotFull, 1.7);
        double vMax = vFull; // the speed cap is TeleOpDrive's budget (External.speedCap)
        double vProfile = Math.min(vMax, StrictMath.sqrt(2.0 * a * remaining));
        double vToward = s.vxMPerS * dirX + s.vyMPerS * dirY;
        if (!(vCmd > 0.0)) {
            vCmd = Math.max(0.0, Math.min(vMax, finite(vToward) ? vToward : 0.0));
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

    /** A track's predicted keep-out circle crosses the path ahead within the look-ahead of travel. */
    private boolean crossed(RobotState s, WorldView world, double tS) {
        double look = tuned(slotLook, 1.5);
        double speed = Math.max(0.3, StrictMath.hypot(s.vxMPerS, s.vyMPerS));
        double horizonM = speed * look;
        double sigmaK = tuned(slotSigmaK, 2.0);
        int n = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
        for (int r = 0; r < n; r++) {
            if (!(world.robotConf(r) >= MIN_TRACK_CONF)) {
                continue;
            }
            double rad = world.robotRadiusM(r) + StaticKeepOuts.HALF_SIDE_M + sigmaK * sigma(world, r);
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

    private static double sigma(WorldView w, int r) {
        double sg = w.robotSigmaM(r);
        return finite(sg) && sg > 0.0 ? sg : 0.0;
    }

    /** Fills and posts the path request from the pose to the goal with the tracks as circles. */
    private void askPath(RobotState s, WorldView world, boolean red, boolean liftUp, double tS) {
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
        req.liftUp = liftUp;
        req.autoPeriod = false;
        req.red = red;
        double look = tuned(slotLook, 1.5);
        double sigmaK = tuned(slotSigmaK, 2.0);
        int n = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
        int k = 0;
        for (int r = 0; r < n && k < PathRequest.MAX_OBSTACLES; r++) {
            if (!(world.robotConf(r) >= MIN_TRACK_CONF)) {
                continue;
            }
            req.obstacleX[k] = world.robotXM(r);
            req.obstacleY[k] = world.robotYM(r);
            req.obstacleR[k] = world.robotRadiusM(r) + StaticKeepOuts.HALF_SIDE_M + sigmaK * sigma(world, r);
            req.obstacleFromS[k] = tS;
            req.obstacleToS[k] = tS + 2.0 * look;
            k++;
        }
        req.obstacleCount = k;
        lastRepathS = tS;
        paths.request(req);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    // ------------------------------------------------------------------------------------------------ External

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

    /** The goal is reached (inside the tolerances for the settle window), or held. */
    public boolean done() {
        return done;
    }

    /** A path is being followed (not the detour or the finishing move). */
    public boolean following() {
        return active && mode == DriveGoal.MODE_PATH && havePath && !finishing;
    }

    /** Distance to the goal on the last step (m). */
    public double distanceM(RobotState s) {
        return StrictMath.hypot(goalX - s.xM, goalY - s.yM);
    }

    public long repaths() {
        return repaths;
    }

    public long pathsUsed() {
        return pathsUsed;
    }

    /** The drive-to-pose controller of the finishing moves (tests). */
    public DriveToPose pose() {
        return pose;
    }

    /** The newest path being followed. */
    public PathResult path() {
        return path;
    }
}
