package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

import java.util.SplittableRandom;

/**
 * The FLOWERs' POLLEN stacks and the shovel drain (TEST-PLAN.md 6.3 shovel row; M5-PLAN.md 5; SHOVEL-SPEC-v2 16, every
 * number [VERIFY SHOVEL-v2]). FLOWER only: the shovel never takes a loose ball.
 *
 * <ul>
 * <li>Each FLOWER starts with 4 POLLEN (manual 10.3.1) on its axis ({@code FieldConfig} FLOWER axes).</li>
 * <li><b>Insert:</b> with the robot docked (the FLOWER axis inside the bed's reach in front of the robot, within the
 * dock's lateral gate) and the bail at INSERT, the bed is under the stack: the whole stack rests on it (transitive
 * CONTROL, G407 counts all of it).</li>
 * <li><b>Drain:</b> a ball leaves the bed only while the bail is tilted to at least the stack's start slope (drawn per
 * seed) and below the docked limit, with the intake roller pulling in, and the path has room at the mouth; the first
 * after {@link #FIRST_S}, then one every {@link #INTERVAL_S} (+/-20% per seed, TEST-PLAN.md 6.3) [est].</li>
 * <li><b>Undock:</b> backing off with balls still on the bed leaves them in the FLOWER (the bed slides out from under).</li>
 * </ul>
 * The dock reach and the start slope are estimates, not field-CAD numbers: they are measured on the team's own FLOWER.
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
    /** First ball and the interval between balls (s) [est; TEST-PLAN.md 6.3: one every 0.35 s, +/-20%]. */
    public static final double FIRST_S = 0.40;
    public static final double INTERVAL_S = 0.35;
    /** Smallest inward roller speed for the hand-off (m/s) [est]. */
    public static final double MIN_ROLLER_MPS = 0.5;

    public final double[] axisX = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    public final double[] axisY = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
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

    /** Hands a drained POLLEN to the robot. */
    interface Feed {
        boolean room();

        void feed(long nowNs);
    }
}
