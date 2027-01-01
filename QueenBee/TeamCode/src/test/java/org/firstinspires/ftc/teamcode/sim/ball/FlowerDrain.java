package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.sim.SimTruth;

import java.util.SplittableRandom;

/**
 * FLOWER POLLEN stacks and the shovel drain [VERIFY SHOVEL-v2]. Docked with the bail at INSERT the whole stack
 * rests on the bed (all count as CONTROL); balls drain one at a time only while tilted with the intake pulling;
 * backing off leaves them.
 */
public final class FlowerDrain {
    /** FLOWERs and the POLLEN each starts with (manual 10.3.1). */
    public static final int FLOWERS = 4;
    public static final int START_POLLEN = 4;
    /** The FLOWER axis must sit this far ahead of the front face for the bed to be under the stack (m) [est, MEASURE]. */
    public static final double DOCK_AHEAD_MIN_M = 0.02;
    public static final double DOCK_AHEAD_MAX_M = 0.12;
    /** The dock's lateral gate (m) [VERIFY SHOVEL-v2]. */
    public static final double DOCK_LATERAL_M = 0.050;
    /** The bail counts as at INSERT below this angle (deg) [VERIFY SHOVEL-v2]. */
    public static final double INSERT_TOL_DEG = 2.0;
    /** Docked tilt limit: above this the bed is not a drain any more (deg) [VERIFY SHOVEL-v2]. */
    public static final double DOCKED_MAX_DEG = 17.5;
    /** The stack starts to roll at a slope drawn per seed in this range (deg) [est, the bench start slope]. */
    public static final double START_SLOPE_MIN_DEG = 7.5;
    public static final double START_SLOPE_MAX_DEG = 10.5;
    /** First ball and the interval between balls (s) [est;: one every 0.35 s, +/-20%]. */
    public static final double FIRST_S = 0.40;
    public static final double INTERVAL_S = 0.35;
    /** Smallest inward roller speed for the hand-off (m/s) [est]. */
    public static final double MIN_ROLLER_MPS = 0.5;

    public final double[] axisX = SimTruth.flowerX.clone();
    public final double[] axisY = SimTruth.flowerY.clone();
    /** POLLEN left in each FLOWER (not counting the bed). */
    public final int[] pollen = new int[FLOWERS];
    /** This seed's start slope and interval. */
    public final double startSlopeDeg;
    public final double intervalS;

    /** Balls on the bed and the FLOWER they came from (-1: none). */
    public int bedBalls;
    public int bedFlower = -1;
    private double drainTimerS;
    private int drained;
    /** Balls drained into the robot so far, and how many times a stack was lifted. */
    public int drainedTotal;
    public int inserts;
    /** The bail angle at which the newest stack started to drain (deg; NaN before one). */
    public double startedAtDeg = Double.NaN;

    public FlowerDrain(long seed, boolean spread) {
        SplittableRandom rng = new SplittableRandom(seed);
        double u = rng.nextDouble();
        double v = rng.nextDouble();
        startSlopeDeg = spread ? START_SLOPE_MIN_DEG + u * (START_SLOPE_MAX_DEG - START_SLOPE_MIN_DEG)
                : 0.5 * (START_SLOPE_MIN_DEG + START_SLOPE_MAX_DEG);
        intervalS = spread ? INTERVAL_S * (0.8 + 0.4 * v) : INTERVAL_S;
        for (int i = 0; i < FLOWERS; i++) {
            pollen[i] = START_POLLEN;
        }
    }

    /** The FLOWER the robot is docked on (-1: none). */
    public int dockedFlower(RobotTruth r) {
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        for (int i = 0; i < FLOWERS; i++) {
            double dx = axisX[i] - r.xM();
            double dy = axisY[i] - r.yM();
            double fx = c * dx + s * dy - IntakeCapture.HALF_LENGTH_M;
            double fy = -s * dx + c * dy;
            if (fx >= DOCK_AHEAD_MIN_M && fx <= DOCK_AHEAD_MAX_M && Math.abs(fy) <= DOCK_LATERAL_M) {
                return i;
            }
        }
        return -1;
    }

    /** One physics step: insert, drain, or undock. {@code feed} hands a drained ball to the path. */
    void step(double h, long nowNs, RobotTruth r, IndexerPath path, Feed feed) {
        int docked = dockedFlower(r);
        double alpha = r.shovelAlphaDeg();
        if (bedBalls == 0) {
            if (docked >= 0 && alpha <= INSERT_TOL_DEG && pollen[docked] > 0) {
                bedBalls = pollen[docked];
                pollen[docked] = 0;
                bedFlower = docked;
                drainTimerS = 0.0;
                drained = 0;
                inserts++;
            }
            return;
        }
        if (docked != bedFlower) {
            // backed off: the bed slides out and the stack stays in its FLOWER
            pollen[bedFlower] += bedBalls;
            bedBalls = 0;
            bedFlower = -1;
            return;
        }
        boolean tilted = alpha >= startSlopeDeg && alpha <= DOCKED_MAX_DEG;
        if (!tilted || r.intakeSurfaceMps() < MIN_ROLLER_MPS) {
            drainTimerS = 0.0;
            return;
        }
        if (drained == 0 && Double.isNaN(startedAtDeg)) {
            startedAtDeg = alpha;
        }
        drainTimerS += h;
        double due = drained == 0 ? FIRST_S : intervalS;
        if (drainTimerS >= due && feed.room()) {
            drainTimerS = 0.0;
            drained++;
            drainedTotal++;
            bedBalls--;
            feed.feed(nowNs);
            if (bedBalls == 0) {
                bedFlower = -1;
                startedAtDeg = Double.NaN;
            }
        }
    }

    /**
     * The live field: the balls are bodies in {@link AirPhysics}; this hands a ball that reached the turning intake roller
     * to the path and keeps the counts.
     */
    void count(Ball[] balls, RobotTruth r, IndexerPath path, long nowNs) {
        int docked = dockedFlower(r);
        double alpha = r.shovelAlphaDeg();
        int loose = 0;
        java.util.Arrays.fill(pollen, 0);
        for (Ball b : balls) {
            if (b.where == Ball.Where.BED) {
                if (IntakeCapture.rollerGap(AirPhysics.ahead(b, r), b.z, b.radius()) < IntakeCapture.TOUCH_M && r.intakeSurfaceMps() > MIN_ROLLER_MPS
                        && path.canEnter(b.radius())) {
                    b.takenBy(r);
                    double s = Math.max(0.0, -b.offX);
                    b.offX += s;
                    path.enter(b, s, nowNs);
                    b.captures++;
                    drainedTotal++;
                    startedAtDeg = Double.isNaN(startedAtDeg) ? alpha : startedAtDeg;
                } else {
                    loose++;
                }
            } else if (b.where == Ball.Where.FLOWER && b.piece == Ball.POLLEN) {
                pollen[b.flower]++;
            }
        }
        boolean under = docked >= 0 && alpha <= DOCKED_MAX_DEG && (bedFlower == docked || alpha <= INSERT_TOL_DEG);
        if (under && pollen[docked] + loose > 0) {
            inserts += bedFlower == docked ? 0 : 1;
            bedFlower = docked;
            bedBalls = pollen[docked] + loose;
            pollen[docked] = 0;
        } else {
            bedFlower = -1;
            bedBalls = loose;
            startedAtDeg = Double.NaN;
        }
    }

    /** Hands a drained POLLEN to the robot. */
    interface Feed {
        boolean room();

        void feed(long nowNs);
    }
}
