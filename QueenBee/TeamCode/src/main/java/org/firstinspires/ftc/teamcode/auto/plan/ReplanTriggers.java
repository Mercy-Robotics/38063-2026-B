package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * When to re-plan while a task runs. Rate-limited to {@code replanMinIntervalS} and quiet within {@code noReplanM} of
 * the running leg's goal. Call {@link #posted} at every post and {@link #check} once per loop. Pure, allocation-free.
 */
public final class ReplanTriggers {
    public static final int NONE = 0;
    public static final int POSE_JUMP = 1;
    public static final int HELD_CHANGED = 2;
    public static final int UP_FLIPPED = 3;
    public static final int SOURCE_GONE = 4;
    public static final int SOURCE_NEW = 5;
    public static final int TIME_MARK = 6;
    public static final int NEW_TRACK = 7;
    public static final int INSURANCE = 8;
    /** AUTO times that force a re-plan (s). */
    public static final double MARK_1_S = 20.0;
    public static final double MARK_2_S = 25.0;
    /** TeleOp insurance period (s). */
    public static final double INSURANCE_S = 2.0;
    /** A source change worth a re-plan (balls). */
    public static final double SOURCE_STEP = 0.9;

    private double lastPostS = -1e9;
    private int heldAtPost;
    private boolean upAtPost;
    private double gardenAtPost;
    private double dropAtPost;
    private double wallAtPost;
    private int seenAtPost;
    private int robotsAtPost;
    private double prevX = Double.NaN;
    private double prevY = Double.NaN;
    private double prevVx;
    private double prevVy;
    private double prevT;
    private boolean jumped;

    public void reset() {
        lastPostS = -1e9;
        prevX = Double.NaN;
        prevY = Double.NaN;
        jumped = false;
    }

    public void posted(WorldSnapshot s, double tS) {
        lastPostS = tS;
        heldAtPost = s.heldCount;
        upAtPost = s.ourUpIsAudience;
        gardenAtPost = s.gardenExp;
        dropAtPost = s.partnerDropExp;
        wallAtPost = s.wallRowExp;
        seenAtPost = s.seenCount;
        robotsAtPost = s.robotCount;
    }

    /** A move between loops that the last velocity does not explain is a relocalization. */
    public void watchPose(double x, double y, double vx, double vy, double tS, PlannerConfig c) {
        if (!Double.isNaN(prevX)) {
            double dt = tS - prevT;
            dt = dt > 0.0 && dt < 0.5 ? dt : 0.0;
            double dx = x - prevX - prevVx * dt;
            double dy = y - prevY - prevVy * dt;
            if (dx * dx + dy * dy > c.poseJumpM * c.poseJumpM) {
                jumped = true;
            }
        }
        prevX = x;
        prevY = y;
        prevVx = Double.isNaN(vx) ? 0.0 : vx;
        prevVy = Double.isNaN(vy) ? 0.0 : vy;
        prevT = tS;
    }

    /** The reason to re-plan now, or {@link #NONE}. {@code distToGoalM} is the running leg's (NaN: no leg). */
    public int check(WorldSnapshot s, double tS, PlannerConfig c, double distToGoalM) {
        if (tS - lastPostS < c.replanMinIntervalS) {
            return NONE;
        }
        if (!Double.isNaN(distToGoalM) && distToGoalM < c.noReplanM) {
            return NONE;
        }
        if (jumped) {
            jumped = false;
            return POSE_JUMP;
        }
        // the running task's own progress is no news: a pickup raises the count and empties its source, a volley lowers
        // the count, and a TIP that settles during a pickup can wait for the next plan
        int k = s.commitKind;
        boolean picking = k == TaskKind.COLLECT_GARDEN.ordinal() || k == TaskKind.COLLECT_LANE.ordinal()
                || k == TaskKind.COLLECT_SPILL.ordinal() || k == TaskKind.COLLECT_SEEN.ordinal()
                || k == TaskKind.COLLECT_LOADING_ZONE.ordinal() || k == TaskKind.FLOWER_PULL.ordinal();
        boolean shooting = k == TaskKind.SHOOT.ordinal();
        if (s.ourUpIsAudience != upAtPost && !picking) {
            return UP_FLIPPED;
        }
        if (s.heldCount != heldAtPost && !(picking && s.heldCount > heldAtPost)
                && !(shooting && s.heldCount < heldAtPost)) {
            return HELD_CHANGED;
        }
        if (!picking && (gardenAtPost - s.gardenExp > SOURCE_STEP || dropAtPost - s.partnerDropExp > SOURCE_STEP)) {
            return SOURCE_GONE;
        }
        if (s.wallRowExp - wallAtPost > SOURCE_STEP || s.seenCount > seenAtPost) {
            return SOURCE_NEW;
        }
        if (s.horizon == Horizon.AUTO) {
            if (lastPostS < MARK_1_S && tS >= MARK_1_S || lastPostS < MARK_2_S && tS >= MARK_2_S) {
                return TIME_MARK;
            }
        } else {
            if (s.robotCount > robotsAtPost) {
                return NEW_TRACK;
            }
            if (tS - lastPostS >= INSURANCE_S) {
                return INSURANCE;
            }
        }
        return NONE;
    }
}
