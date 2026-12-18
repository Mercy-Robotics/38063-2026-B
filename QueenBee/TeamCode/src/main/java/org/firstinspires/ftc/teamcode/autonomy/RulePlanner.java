package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.TrackKind;

/**
 * The rule-based TeleOp planner (AUTONOMY.md 6.2 and 9, "worker failure: rule-based fallback"): the AUTONOMOUS mode's
 * {@link TaskPlanner} until lane A's {@code HorizonSearch} lands, and its fallback after. One task per post, on the
 * {@link Horizon#TELEOP} and {@link Horizon#ENDGAME} horizons, chosen by {@link LegTimes}:
 * <ol>
 *   <li>Full (4 held), or holding with nothing worth collecting, or the endgame cut-off: <b>SHOOT</b> from the score spot
 *   with the shortest drive (a spot with a robot within {@link #SPOT_BUSY_M} or claimed by a hint is skipped);</li>
 *   <li>else <b>COLLECT_SEEN</b> the reachable ball (POLLEN or our NECTAR, confidence over {@link #MIN_BALL_CONF}) with
 *   the best value per second (a cluster within {@link #CLUSTER_M} counts more; a ball near an opponent, or near any
 *   robot while the defender hint is on, costs more);</li>
 *   <li>else in the endgame <b>PARK</b> (the forced park drives; the task only holds); else <b>SCAN</b> (hold and look).</li>
 * </ol>
 * <b>The park spot</b> is Pmid, or when a robot track stands on or right beside it ({@link #PARK_CLEAR_M}) or a
 * blocked PARK marked it ({@link #blockPark}, {@link #PARK_BLOCK_S}), the free one of Plow and Phigh with the shorter
 * drive: all three are legal spots in our LOADING ZONE ({@code ParkSpots}). The chosen spot is kept while it stays free;
 * with none free, the spot whose block ends first.
 * FLOWER pulls are left to the driver's LT assist (the shovel sim is not trusted yet, SURVEY.md 7). The plan runs inside
 * {@link #post} on the caller's thread: bounded (at most 64 balls by 3 spots), allocation-free. One instance per robot.
 */
public final class RulePlanner implements TaskPlanner {
    /** Robot capacity (G407). */
    public static final int CAPACITY = 4;
    /** A score spot is busy with a robot this close beyond both footprints (m). */
    public static final double SPOT_BUSY_M = 0.10;
    /** What a busy spot costs (s): a standing robot on it, a moving one (it is passing) [est]. */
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
    static final int MAX_SKIPS = 8;
    /** The park leg starts this far out from the spot, on the straight-in line (m; {@code ForcedPark.STRAIGHT_IN_M}). */
    public static final double PARK_STAGE_M = 0.30;
    /** The park is due when the time left is under the park drive plus this (s) [est]. */
    public static final double PARK_LEAD_S = 6.0;
    /** The park is due at this time left at the latest (s): the baseline drive team leaves at 0:20 [est]. */
    public static final double PARK_MIN_LEFT_S = 12.0;
    /** The time the park's straight-in and settle take after the staging point (s) [est]. */
    public static final double PARK_FINISH_S = 2.0;
    /** A park spot a blocked PARK left stays out of the choice this long (s) [est]. */
    public static final double PARK_BLOCK_S = 6.0;
    /**
     * A robot square closer than this to our footprint on a park spot takes it (m) [est]: a robot right beside the spot
     * keeps the avoider from driving in, so the spot is no use to us.
     */
    public static final double PARK_CLEAR_M = 0.05;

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
    private double shootByLeftS = 12.0;
    private IntentHints hints;
    /** Extra clearance from the grown HIVE box for a score spot (the spot pose jitters while the turret settles). */
    static final double SPOT_HIVE_PAD_M = 0.05;
    private double hiveGrow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
    private final double[] parkPose = new double[3];
    private final double[] spotPose = new double[3];
    private final double[] parkBlockedUntil = new double[ParkSpots.COUNT];
    private int parkSpot = ParkSpots.MID;
    private double failedAtS = Double.NEGATIVE_INFINITY;

    /** {@code legs}: the drive-time model ({@code nav/LegGraph}); {@code spots}: the score spots. Setup only. */
    public RulePlanner(LegTimes legs, ShotSpots spots) {
        this.legs = legs;
        this.spots = spots;
    }

    /** This loop's facts the snapshot does not carry: alliance, time left in TeleOp, the hints. */
    public void context(Alliance a, double timeLeftS, double shootByLeftS, IntentHints hints, double hiveGrow) {
        this.alliance = a == null ? Alliance.RED : a;
        this.timeLeftS = timeLeftS;
        this.shootByLeftS = shootByLeftS;
        this.hints = hints;
        this.hiveGrow = hiveGrow;
    }

    /** Skips targets near (x, y) for {@link #SKIP_S} (a failed pickup or a blocked spot). */
    public void skip(double x, double y, double tS) {
        skip(x, y, tS, SKIP_S);
    }

    /** Skips targets near (x, y) for {@code durS} (a blocked task: the robot that blocked it may stay). */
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

    @Override
    public void post(WorldSnapshot w, Horizon horizon) {
        seq++;
        result.clear();
        result.valid = true;
        result.seq = seq;
        result.snapshotSeq = w.seq;
        result.worldVersion = w.worldVersion;
        result.horizon = horizon;
        result.fallback = true;
        Task t = result.first;
        t.clear();
        int held = w.heldCount;
        boolean late = timeLeftS <= shootByLeftS;
        // a failed task while holding: score what we hold first (a jammed or blocked pickup does not hold the balls)
        boolean recentFail = held > 0 && w.tS - failedAtS < SKIP_S;
        boolean collect = held < CAPACITY && !late && !recentFail && pickBall(w, t);
        int nodes = w.ballCount;
        if (collect && held > 0) {
            // holding some: collect only if the ball is close enough to be worth the detour before shooting
            double shootS = bestSpot(w, null);
            if (t.durationS > Math.max(4.0, shootS)) {
                collect = false;
            }
        }
        if (!collect && held > 0) {
            Task s = t;
            s.clear();
            if (bestSpot(w, s) < Double.POSITIVE_INFINITY) {
                s.kind = TaskKind.SHOOT;
                s.count = held;
                s.expectedPts = held * CELL_PTS;
            } else {
                s.kind = TaskKind.SCAN;
            }
        } else if (!collect) {
            t.clear();
            t.kind = horizon == Horizon.ENDGAME || late ? TaskKind.PARK : TaskKind.SCAN;
            t.xM = w.xM;
            t.yM = w.yM;
            t.headingRad = w.headingRad;
        }
        if (parkDue(w.xM, w.yM, w.headingRad, timeLeftS)) {
            t.clear();
            t.kind = TaskKind.PARK;                        // the park beats every other task once it is due
        }
        if (t.kind == TaskKind.PARK) {
            choosePark(w);
            parkPose(parkPose);
            t.xM = parkPose[0];
            t.yM = parkPose[1];
            t.headingRad = parkPose[2];
            t.targetId = parkSpot;
            t.durationS = parkTimeS(w.xM, w.yM, w.headingRad);
            t.expectedPts = 0.0;
        }
        result.sequenceLength = 1;
        result.candidateCount = 0;
        result.nodes = nodes;
        result.leaves = 1;
        result.objective = t.durationS > 0.0 ? t.expectedPts / t.durationS : 0.0;
    }

    /**
     * A park spot's pose (F) for an alliance, facing the wall (the straight-in leg of AUTO-PLANNER.md 12.3), into
     * {@code out[0..2]}. The forced park re-chooses its own spot at its takeover and finishes from there.
     */
    public static void parkPose(Alliance a, int spot, double[] out) {
        ParkSpots.pose(a, spot, 1, out);
    }

    /** The autonomy's park pose: the chosen spot ({@link #parkSpot}) facing the wall, into {@code out[0..2]}. */
    public void parkPose(double[] out) {
        parkPose(alliance, parkSpot, out);
    }

    /** The park spot the autonomy drives to ({@code ParkSpots.LOW}, MID, or HIGH). */
    public int parkSpot() {
        return parkSpot;
    }

    /** Marks a park spot blocked for {@link #PARK_BLOCK_S} (a PARK that could not reach it). */
    public void blockPark(int spot, double tS) {
        if (spot >= 0 && spot < ParkSpots.COUNT) {
            parkBlockedUntil[spot] = tS + PARK_BLOCK_S;
        }
    }

    /**
     * Picks the park spot from the snapshot: the current spot while it stays free, else Pmid if free, else the free one
     * of Plow and Phigh with the shorter drive; with none free, the spot whose block ends first (Pmid on a tie). Free:
     * not blocked and no robot track on it. {@link #reset} starts on Pmid.
     */
    void choosePark(WorldSnapshot w) {
        if (w.tS >= parkBlockedUntil[parkSpot] && !spotTaken(w, parkSpot)) {
            return;                                        // kept while free: no switching back and forth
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

    /** A robot track in the snapshot overlaps our footprint on park spot {@code spot}. */
    boolean spotTaken(WorldSnapshot w, int spot) {
        parkPose(alliance, spot, spotPose);
        for (int r = 0; r < w.robotCount; r++) {
            if (overlapsSpot(w.robotX[r], w.robotY[r], w.robotR[r])) {
                return true;
            }
        }
        return false;
    }

    /** A robot track in the world view overlaps our footprint on park spot {@code spot} (the running PARK's check). */
    public boolean spotTaken(org.firstinspires.ftc.teamcode.world.WorldView w, int spot) {
        parkPose(alliance, spot, spotPose);
        int n = Math.min(w.robotCount(), org.firstinspires.ftc.teamcode.world.WorldView.MAX_ROBOTS);
        for (int r = 0; r < n; r++) {
            if (overlapsSpot(w.robotXM(r), w.robotYM(r), w.robotRadiusM(r))) {
                return true;
            }
        }
        return false;
    }

    /** A robot square (its circle's inscribed square) at (x, y) within {@link #PARK_CLEAR_M} of ours on the spot. */
    private boolean overlapsSpot(double x, double y, double radius) {
        double reach = radius / StrictMath.sqrt(2.0) + StaticKeepOuts.HALF_SIDE_M + PARK_CLEAR_M;
        return Math.abs(x - spotPose[0]) < reach && Math.abs(y - spotPose[1]) < reach;
    }

    /** The drive time from (x, y, h) to the chosen park spot's staging point plus the straight-in and settle (s). */
    public double parkTimeS(double x, double y, double h) {
        return parkTimeS(x, y, h, parkSpot);
    }

    /** The drive time from (x, y, h) to park spot {@code spot}'s staging point plus the straight-in and settle (s). */
    double parkTimeS(double x, double y, double h, int spot) {
        parkPose(alliance, spot, spotPose);
        double ap = ParkSpots.approachRad(alliance);
        double sx = spotPose[0] - PARK_STAGE_M * StrictMath.cos(ap);
        double sy = spotPose[1] - PARK_STAGE_M * StrictMath.sin(ap);
        return legs.legTimeS(x, y, h, sx, sy, spotPose[2], false) + PARK_FINISH_S;
    }

    /** The park is due: time left at most the park time plus {@link #PARK_LEAD_S}, or {@link #PARK_MIN_LEFT_S}. */
    public boolean parkDue(double x, double y, double h, double leftS) {
        if (!(leftS < Double.POSITIVE_INFINITY)) {
            return false;
        }
        return leftS <= PARK_MIN_LEFT_S || leftS <= parkTimeS(x, y, h) + PARK_LEAD_S;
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
            double ax = approachX;
            double ay = approachY;
            double time = legs.legTimeS(w.xM, w.yM, w.headingRad, ax, ay, approachH, false) + PICKUP_S;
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
     * The approach pose for a ball at (bx, by): our center {@link #APPROACH_M} behind it, facing it, from our side, or
     * straight off a wall or the HIVE frame when the ball is close to one. False when no approach is clear. Writes the
     * pose into {@code t} (x, y, heading = the approach direction) when given.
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
        // near a wall: straight at the wall; near the HIVE: straight at the frame
        double wall = StaticKeepOuts.HALF_SIDE_M + 0.12;
        double size = FieldFrames.SIZE_M;
        if (bx < wall) {
            ux = -1.0;
            uy = 0.0;
        } else if (bx > size - wall) {
            ux = 1.0;
            uy = 0.0;
        } else if (by < wall) {
            ux = 0.0;
            uy = -1.0;
        } else if (by > size - wall) {
            ux = 0.0;
            uy = 1.0;
        }
        for (int attempt = 0; attempt < 2; attempt++) {
            double ax = bx - ux * APPROACH_M;
            double ay = by - uy * APPROACH_M;
            if (StaticKeepOuts.insideField(ax, ay, StaticKeepOuts.HALF_SIDE_M + 0.02)
                    && !StaticKeepOuts.insideHive(ax, ay, hiveGrow)) {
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
            // try straight in toward the HIVE frame's center from outside
            double hx = StaticKeepOuts.HIVE_CX_M - bx;
            double hy = StaticKeepOuts.HIVE_CY_M - by;
            double hd = StrictMath.hypot(hx, hy);
            if (!(hd > 1e-6)) {
                return false;
            }
            ux = hx / hd;
            uy = hy / hd;
            // the nearest face's normal instead of the diagonal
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

    /** The fastest free score spot; writes it into {@code t} (when given); returns its drive time (+inf: none). */
    private double bestSpot(WorldSnapshot w, Task t) {
        spots.setAudienceUp(w.ourUpIsAudience);
        spots.update(alliance);
        double best = Double.POSITIVE_INFINITY;
        int pick = -1;
        boolean faceClaimed = hints != null && hints.partnerFace(w.tS);
        for (int i = 0; i < ShotSpots.COUNT; i++) {
            if (!spots.usable(i) || faceClaimed && i == 1 || skipped(spots.x(i), spots.y(i), w.tS)
                    || StaticKeepOuts.hiveDistance(spots.x(i), spots.y(i), 0.0) < hiveGrow + SPOT_HIVE_PAD_M) {
                continue;                                  // the turn at the spot sweeps the half-diagonal: keep it off
            }
            double time = legs.legTimeS(w.xM, w.yM, w.headingRad, spots.x(i), spots.y(i), spots.heading(i), false);
            for (int r = 0; r < w.robotCount; r++) {
                double d = StrictMath.hypot(w.robotX[r] - spots.x(i), w.robotY[r] - spots.y(i));
                if (d < StaticKeepOuts.HALF_SIDE_M + w.robotR[r] + SPOT_BUSY_M) {
                    // a robot on the spot: a standing one costs the wait for it to leave, a moving one half of that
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

    public void reset() {
        seq = 0;
        polledSeq = 0;
        for (int i = 0; i < MAX_SKIPS; i++) {
            skipUntil[i] = Double.NEGATIVE_INFINITY;
        }
        failedAtS = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < ParkSpots.COUNT; i++) {
            parkBlockedUntil[i] = Double.NEGATIVE_INFINITY;
        }
        parkSpot = ParkSpots.MID;
    }
}
