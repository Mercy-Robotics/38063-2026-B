package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

import java.util.Arrays;

/**
 * The rule-based TeleOp planner: the default for the AUTONOMOUS mode, and the fallback when a primary planner goes
 * silent. One task per post: PARK once it is due; SHOOT when full, out of worthwhile balls, or near the end; else
 * COLLECT_SEEN the ball with the best value per second; else PARK (endgame) or SCAN, which drives to look where balls
 * should be. FLOWER pulls are left to the driver's assist.
 * Runs on the caller's thread: bounded and allocation-free.
 */
public final class RulePlanner implements TaskPlanner {
    /** Robot capacity (G407). */
    public static final int CAPACITY = 4;
    /** A score spot is busy with a robot this close beyond both footprints (m). */
    public static final double SPOT_BUSY_M = 0.10;
    /** What a busy spot costs (s): a standing robot on it, or a passing one [est]. */
    public static final double SPOT_BUSY_STILL_S = 8.0;
    public static final double SPOT_BUSY_MOVING_S = 2.0;
    /** Balls below this confidence are not targets. */
    public static final double MIN_BALL_CONF = 0.3;
    /** Balls within this of the target count as one pickup (m). */
    public static final double CLUSTER_M = 0.35;
    /** A ball this close to an opponent costs {@link #CONTESTED_S} more (m). */
    public static final double CONTESTED_M = 0.6;
    public static final double CONTESTED_S = 2.0;
    /** The pickup approach: our center this far behind the ball on the approach line (m). */
    public static final double APPROACH_M = StaticKeepOuts.HALF_SIDE_M + 0.30;
    /** The capture drive goes this far past the ball's center (m). */
    public static final double THROUGH_M = 0.06;
    /** A pickup costs this on top of the drive (s) [est]. */
    public static final double PICKUP_S = 0.8;
    /** Shooting time per ball (s) [est]. */
    public static final double SHOT_S = 0.6;
    /** Points per ball in our CELL (Table 10-2). */
    public static final double CELL_PTS = 2.0;
    /** Failed targets are skipped this long (s). */
    public static final double SKIP_S = 4.0;
    /** No new pickups this long before the end: shoot what is held, then park (s) [est]. */
    static final double SHOOT_BY_LEFT_S = 14.0;
    private static final double HIVE_GROW_M = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
    static final int MAX_SKIPS = 8;
    /**
     * The park leg starts this far out from the spot, on the straight-in line (m; {@code ForcedPark.STRAIGHT_IN_M}).
     */
    public static final double PARK_STAGE_M = 0.30;
    /** The park is due when the time left is under the park drive plus this (s) [est]. */
    public static final double PARK_LEAD_S = 6.0;
    /** The park is due at this time left at the latest (s) [est]. */
    public static final double PARK_MIN_LEFT_S = 12.0;
    /** The straight-in and settle after the staging point (s) [est]. */
    public static final double PARK_FINISH_S = 2.0;
    /** A blocked park spot stays out of the choice this long (s) [est]. */
    public static final double PARK_BLOCK_S = 6.0;
    /** A robot closer than this to our footprint on a park spot takes it (m) [est]: the avoider would keep us out. */
    public static final double PARK_CLEAR_M = 0.05;

    /**
     * Where to look for balls (RED, m): the place to stand, the spot to look at, and its weight [est]. They face outward,
     * so the HIVE stays behind the robot. In order: our GARDEN, our wall FLOWER, the LOADING ZONE, their GARDEN, their
     * wall FLOWER, and the audience FLOWER.
     */
    private static final double[][] LOOK = {
            {1.0, 0.6, 0.33, 0.07, 1.5},
            {0.6, 1.8, FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, 1.0},
            {1.0, 3.0, 0.18, 2.72, 1.5},
            {2.6, 3.0, 3.33, 3.58, 1.0},
            {3.0, 1.8, FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, 1.0},
            {2.6, 0.6, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M, 1.0}};
    /** This close to the place to stand, the look is over (m). */
    static final double LOOK_TOL_M = 0.35;
    /** And facing within this of the place to look at (rad). */
    static final double LOOK_TOL_RAD = 0.3;
    /** A look point that cannot be reached is given up after this (s). */
    static final double LOOK_BOX_S = 6.0;
    /** A look point is worth no more after this long (s). */
    static final double LOOK_AGE_S = 30.0;

    private final double[] lookedS = new double[LOOK.length];
    private int look = -1;
    private double lookSinceS;

    private final LegTimes legs;
    private final ShotSpots spots;
    private final PlanResult result = new PlanResult();
    private final double[] skipX = new double[MAX_SKIPS];
    private final double[] skipY = new double[MAX_SKIPS];
    private final double[] skipUntil = new double[MAX_SKIPS];
    private int skipNext;
    private long seq;
    private long polledSeq;
    private Alliance alliance = Alliance.RED;
    private double timeLeftS = Double.POSITIVE_INFINITY;
    private IntentHints hints;
    /** Extra clearance from the grown HIVE box for a score spot (the pose jitters while the turret settles). */
    static final double SPOT_HIVE_PAD_M = 0.05;
    private final double[] spotPose = new double[3];
    private final double[] parkBlockedUntil = new double[ParkSpots.COUNT];
    private int parkSpot = ParkSpots.MID;
    private double failedAtS = Double.NEGATIVE_INFINITY;

    public RulePlanner(LegTimes legs, ShotSpots spots) {
        this.legs = legs;
        this.spots = spots;
        Arrays.fill(lookedS, Double.NEGATIVE_INFINITY);
    }

    /** This loop's facts that the snapshot does not carry. */
    public void context(Alliance a, double timeLeftS, IntentHints hints) {
        this.alliance = a == null ? Alliance.RED : a;
        this.timeLeftS = timeLeftS;
        this.hints = hints;
    }

    /** Skips targets near (x, y) for {@code durS}. */
    public void skip(double x, double y, double tS, double durS) {
        skipX[skipNext] = x;
        skipY[skipNext] = y;
        skipUntil[skipNext] = tS + durS;
        skipNext = (skipNext + 1) % MAX_SKIPS;
        failedAtS = tS;
    }

    private boolean skipped(double x, double y, double tS) {
        for (int i = 0; i < MAX_SKIPS; i++) {
            if (tS < skipUntil[i] && StrictMath.hypot(x - skipX[i], y - skipY[i]) < CLUSTER_M) {
                return true;
            }
        }
        return false;
    }

    /** The look point in progress was abandoned: it counts as looked at. */
    void dropLook(double tS) {
        if (look >= 0) {
            lookedS[look] = tS;
            look = -1;
        }
    }

    /** SCAN: drive to the look point with the most to find per second, not one just looked at. */
    private void lookAround(WorldSnapshot w, Task t) {
        boolean blue = alliance == Alliance.BLUE;
        double size = FieldFrames.SIZE_M;
        if (look >= 0) {
            double sx = blue ? size - LOOK[look][0] : LOOK[look][0];
            double sy = blue ? size - LOOK[look][1] : LOOK[look][1];
            double atX = blue ? size - LOOK[look][2] : LOOK[look][2];
            double atY = blue ? size - LOOK[look][3] : LOOK[look][3];
            boolean faced = Math.abs(FieldFrames.wrapRad(StrictMath.atan2(atY - sy, atX - sx) - w.headingRad))
                    < LOOK_TOL_RAD;
            if (StrictMath.hypot(sx - w.xM, sy - w.yM) < LOOK_TOL_M && faced || w.tS - lookSinceS > LOOK_BOX_S) {
                lookedS[look] = w.tS;
                look = -1;
            }
        }
        if (look < 0) {
            double best = -1.0;
            for (int i = 0; i < LOOK.length; i++) {
                double sx = blue ? size - LOOK[i][0] : LOOK[i][0];
                double sy = blue ? size - LOOK[i][1] : LOOK[i][1];
                double score = Math.min(LOOK_AGE_S, w.tS - lookedS[i]) * LOOK[i][4]
                        / (1.0 + legs.legTimeS(w.xM, w.yM, w.headingRad, sx, sy, w.headingRad, false));
                if (score > best) {
                    best = score;
                    look = i;
                }
            }
            lookSinceS = w.tS;
        }
        t.clear();
        t.kind = TaskKind.SCAN;
        t.targetId = look;
        t.xM = blue ? size - LOOK[look][0] : LOOK[look][0];
        t.yM = blue ? size - LOOK[look][1] : LOOK[look][1];
        double atX = blue ? size - LOOK[look][2] : LOOK[look][2];
        double atY = blue ? size - LOOK[look][3] : LOOK[look][3];
        t.headingRad = StrictMath.atan2(atY - t.yM, atX - t.xM);
    }

    @Override
    public void post(WorldSnapshot w, Horizon horizon) {
        seq++;
        result.clear();
        result.valid = true;
        result.seq = seq;
        result.snapshotSeq = w.seq;
        result.horizon = horizon;
        result.fallback = true;
        Task t = result.first;
        t.clear();
        int held = w.heldCount;
        boolean late = timeLeftS <= SHOOT_BY_LEFT_S;
        // After a failed task while holding, score first: a jammed or blocked pickup must not strand the balls.
        boolean recentFail = held > 0 && w.tS - failedAtS < SKIP_S;
        boolean collect = held < CAPACITY && !late && !recentFail && pickBall(w, t);
        if (collect && held > 0) {
            collect = !(t.durationS > Math.max(4.0, bestSpot(w, null)));
        }
        if (!collect && held > 0) {
            t.clear();
            if (bestSpot(w, t) < Double.POSITIVE_INFINITY) {
                t.kind = TaskKind.SHOOT;
                t.count = held;
                t.expectedPts = held * CELL_PTS;
            } else {
                lookAround(w, t);
            }
        } else if (!collect) {
            if (horizon == Horizon.ENDGAME || late) {
                t.clear();
                t.kind = TaskKind.PARK;
            } else {
                lookAround(w, t);
            }
        }
        if (parkDue(w.xM, w.yM, w.headingRad, timeLeftS)) {
            t.clear();
            t.kind = TaskKind.PARK;
        }
        if (t.kind == TaskKind.PARK) {
            choosePark(w);
            t.durationS = parkTimeS(w.xM, w.yM, w.headingRad, parkSpot);
            t.xM = spotPose[0];
            t.yM = spotPose[1];
            t.headingRad = spotPose[2];
            t.targetId = parkSpot;
            t.expectedPts = 0.0;
        }
        result.sequenceLength = 1;
        result.candidateCount = 0;
        result.nodes = w.ballCount;
        result.leaves = 1;
        result.objective = t.durationS > 0.0 ? t.expectedPts / t.durationS : 0.0;
    }

    /** A park spot's pose (F), facing the wall, into {@code out[0..2]}. */
    public static void parkPose(Alliance a, int spot, double[] out) {
        ParkSpots.pose(a, spot, 1, out);
    }

    public int parkSpot() {
        return parkSpot;
    }

    /** Marks a park spot that a PARK could not reach. */
    public void blockPark(int spot, double tS) {
        if (spot >= 0 && spot < ParkSpots.COUNT) {
            parkBlockedUntil[spot] = tS + PARK_BLOCK_S;
        }
    }

    /**
     * Keeps the current spot while it is free (no switching back and forth); else Pmid, else the closer of Plow and
     * Phigh; with none free, the spot whose block ends first.
     */
    void choosePark(WorldSnapshot w) {
        if (w.tS >= parkBlockedUntil[parkSpot] && !spotTaken(w, parkSpot)) {
            return;
        }
        int pick = -1;
        double best = Double.POSITIVE_INFINITY;
        for (int k = 0; k < ParkSpots.COUNT; k++) {
            int spot = k == 0 ? ParkSpots.MID : k == 1 ? ParkSpots.LOW : ParkSpots.HIGH;
            if (w.tS < parkBlockedUntil[spot] || spotTaken(w, spot)) {
                continue;
            }
            if (spot == ParkSpots.MID) {
                pick = spot;
                break;
            }
            double time = parkTimeS(w.xM, w.yM, w.headingRad, spot);
            if (time < best) {
                best = time;
                pick = spot;
            }
        }
        if (pick < 0) {
            pick = ParkSpots.MID;
            for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
                if (parkBlockedUntil[spot] < parkBlockedUntil[pick]) {
                    pick = spot;
                }
            }
        }
        parkSpot = pick;
    }

    /** A robot track overlaps our footprint on park spot {@code spot}. */
    boolean spotTaken(WorldSnapshot w, int spot) {
        parkPose(alliance, spot, spotPose);
        for (int r = 0; r < w.robotCount; r++) {
            if (overlapsSpot(w.robotX[r], w.robotY[r], w.robotR[r])) {
                return true;
            }
        }
        return false;
    }

    public boolean spotTaken(WorldView w, int spot) {
        return robotOnSpot(w, alliance, spot) >= 0;
    }

    /** The robot track on park spot {@code spot} of alliance {@code a}, or -1. */
    public int robotOnSpot(WorldView w, Alliance a, int spot) {
        return robotOnSpot(w, a, spot, 0);
    }

    /** As {@link #robotOnSpot(WorldView, Alliance, int)}, from track {@code first} on. */
    int robotOnSpot(WorldView w, Alliance a, int spot, int first) {
        parkPose(a, spot, spotPose);
        int n = Math.min(w.robotCount(), WorldView.MAX_ROBOTS);
        for (int r = first; r < n; r++) {
            if (overlapsSpot(w.robotXM(r), w.robotYM(r), w.robotRadiusM(r))) {
                return r;
            }
        }
        return -1;
    }

    /** The robot's square (inscribed in its track circle) within {@link #PARK_CLEAR_M} of ours on the spot. */
    private boolean overlapsSpot(double x, double y, double radius) {
        double reach = radius / StrictMath.sqrt(2.0) + StaticKeepOuts.HALF_SIDE_M + PARK_CLEAR_M;
        return Math.abs(x - spotPose[0]) < reach && Math.abs(y - spotPose[1]) < reach;
    }

    /** Drive time to the spot's staging point plus the straight-in and settle (s). */
    double parkTimeS(double x, double y, double h, int spot) {
        parkPose(alliance, spot, spotPose);
        double ap = ParkSpots.approachRad(alliance);
        double sx = spotPose[0] - PARK_STAGE_M * StrictMath.cos(ap);
        double sy = spotPose[1] - PARK_STAGE_M * StrictMath.sin(ap);
        return legs.legTimeS(x, y, h, sx, sy, spotPose[2], false) + PARK_FINISH_S;
    }

    public boolean parkDue(double x, double y, double h, double leftS) {
        return leftS < Double.POSITIVE_INFINITY
                && (leftS <= PARK_MIN_LEFT_S || leftS <= parkTimeS(x, y, h, parkSpot) + PARK_LEAD_S);
    }

    /** The best pickup into {@code t}; false when none. */
    private boolean pickBall(WorldSnapshot w, Task t) {
        double bestScore = 0.0;
        int best = -1;
        double bestTime = 0.0;
        BallKind ours = alliance == Alliance.RED ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE;
        boolean defender = hints != null && hints.defender(w.tS);
        for (int i = 0; i < w.ballCount; i++) {
            BallKind k = BallKind.of(w.ballKind[i]);
            if (k != BallKind.POLLEN && k != ours || !(w.ballConf[i] >= MIN_BALL_CONF)) {
                continue;
            }
            double bx = w.ballX[i];
            double by = w.ballY[i];
            if (skipped(bx, by, w.tS) || !approach(w, bx, by, null)) {
                continue;
            }
            double time = legs.legTimeS(w.xM, w.yM, w.headingRad, approachX, approachY, approachH, false) + PICKUP_S;
            int near = 1;
            for (int j = 0; j < w.ballCount; j++) {
                if (j != i && StrictMath.hypot(w.ballX[j] - bx, w.ballY[j] - by) < CLUSTER_M
                        && (BallKind.of(w.ballKind[j]) == BallKind.POLLEN || BallKind.of(w.ballKind[j]) == ours)) {
                    near++;
                }
            }
            for (int r = 0; r < w.robotCount; r++) {
                boolean opp = TrackKind.of(w.robotKind[r]) == TrackKind.OPPONENT;
                double d = StrictMath.hypot(w.robotX[r] - bx, w.robotY[r] - by);
                if ((opp || defender) && d < CONTESTED_M) {
                    time += CONTESTED_S;
                }
                if (d < w.robotR[r] + StaticKeepOuts.HALF_SIDE_M) {
                    time = Double.POSITIVE_INFINITY; // under a robot
                }
            }
            double score = Math.min(near, CAPACITY) / time;
            if (score > bestScore) {
                bestScore = score;
                best = i;
                bestTime = time;
            }
        }
        if (best < 0) {
            return false;
        }
        approach(w, w.ballX[best], w.ballY[best], t);
        t.kind = TaskKind.COLLECT_SEEN;
        t.targetId = best;
        t.count = 1;
        t.durationS = bestTime;
        t.expectedPts = CELL_PTS;
        return true;
    }

    private double approachX;
    private double approachY;
    private double approachH;

    /**
     * The approach pose for a ball: {@link #APPROACH_M} behind it on our side, or straight off a wall or the HIVE frame
     * when the ball is close to one. False when none is clear. Also written into {@code t} when given.
     */
    private boolean approach(WorldSnapshot w, double bx, double by, Task t) {
        if (StaticKeepOuts.insideHive(bx, by, StaticKeepOuts.HALF_SIDE_M * 0.5)) {
            return false;
        }
        double dx = bx - w.xM;
        double dy = by - w.yM;
        double d = StrictMath.hypot(dx, dy);
        double ux = d > 1e-6 ? dx / d : 1.0;
        double uy = d > 1e-6 ? dy / d : 0.0;
        double wall = StaticKeepOuts.HALF_SIDE_M + 0.12;
        double lo = FieldFrames.WALL_LOW_M + wall;
        double hi = FieldFrames.WALL_HIGH_M - wall;
        if (bx < lo) {
            ux = -1.0;
            uy = 0.0;
        } else if (bx > hi) {
            ux = 1.0;
            uy = 0.0;
        } else if (by < lo) {
            ux = 0.0;
            uy = -1.0;
        } else if (by > hi) {
            ux = 0.0;
            uy = 1.0;
        }
        for (int attempt = 0; attempt < 2; attempt++) {
            double ax = bx - ux * APPROACH_M;
            double ay = by - uy * APPROACH_M;
            if (StaticKeepOuts.insideField(ax, ay, StaticKeepOuts.HALF_SIDE_M + 0.02)
                    && !StaticKeepOuts.insideHive(ax, ay, HIVE_GROW_M)) {
                approachX = ax;
                approachY = ay;
                approachH = StrictMath.atan2(uy, ux);
                if (t != null) {
                    t.xM = ax;
                    t.yM = ay;
                    t.headingRad = approachH;
                }
                return true;
            }
            // Then straight in toward the HIVE frame's nearest face.
            double hx = StaticKeepOuts.HIVE_CX_M - bx;
            double hy = StaticKeepOuts.HIVE_CY_M - by;
            if (!(StrictMath.hypot(hx, hy) > 1e-6)) {
                return false;
            }
            double fx = Math.abs(bx - StaticKeepOuts.HIVE_CX_M) - StaticKeepOuts.HIVE_HALF_X_M;
            double fy = Math.abs(by - StaticKeepOuts.HIVE_CY_M) - StaticKeepOuts.HIVE_HALF_Y_M;
            if (fx > fy) {
                ux = Math.signum(hx);
                uy = 0.0;
            } else {
                ux = 0.0;
                uy = Math.signum(hy);
            }
        }
        return false;
    }

    /** The fastest free score spot, written into {@code t} when given; returns its drive time (+inf: none). */
    private double bestSpot(WorldSnapshot w, Task t) {
        // The spots are built for RED and turned half a turn for BLUE, which swaps the audience side and the rear.
        spots.setAudienceUp(w.ourUpIsAudience != (alliance == Alliance.BLUE));
        spots.update(alliance);
        double best = Double.POSITIVE_INFINITY;
        int pick = -1;
        boolean faceClaimed = hints != null && hints.partnerFace(w.tS);
        for (int i = 0; i < ShotSpots.COUNT; i++) {
            if (!spots.usable(i) || faceClaimed && i == 1 || skipped(spots.x(i), spots.y(i), w.tS)
                    || StaticKeepOuts.hiveDistance(spots.x(i), spots.y(i), 0.0) < HIVE_GROW_M + SPOT_HIVE_PAD_M) {
                continue;                                  // The turn at the spot sweeps the half diagonal.
            }
            double time = legs.legTimeS(w.xM, w.yM, w.headingRad, spots.x(i), spots.y(i), spots.heading(i), false);
            for (int r = 0; r < w.robotCount; r++) {
                double d = StrictMath.hypot(w.robotX[r] - spots.x(i), w.robotY[r] - spots.y(i));
                if (d < StaticKeepOuts.HALF_SIDE_M + w.robotR[r] + SPOT_BUSY_M) {
                    time += w.robotStationaryS[r] > 0.5 ? SPOT_BUSY_STILL_S : SPOT_BUSY_MOVING_S;
                }
            }
            if (time < best) {
                best = time;
                pick = i;
            }
        }
        if (pick >= 0 && t != null) {
            t.targetId = pick;
            t.xM = spots.x(pick);
            t.yM = spots.y(pick);
            t.headingRad = spots.heading(pick);
            t.durationS = best + SHOT_S * Math.max(1, w.heldCount);
        }
        return best;
    }

    @Override
    public boolean poll(PlanResult out) {
        if (seq == polledSeq) {
            return false;
        }
        polledSeq = seq;
        out.copyFrom(result);
        return true;
    }

    @Override
    public boolean busy() {
        return false;
    }
}
