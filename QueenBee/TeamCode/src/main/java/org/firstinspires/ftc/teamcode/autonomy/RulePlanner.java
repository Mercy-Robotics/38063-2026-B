package org.firstinspires.ftc.teamcode.autonomy;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.shot.CellCount;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.FlowerState;
import org.firstinspires.ftc.teamcode.world.HiveBelief;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The rule-based TeleOp planner: the default for the AUTONOMOUS mode, and the fallback when a primary planner goes
 * silent. One task per post: PARK once it is due; SHOOT when full, out of worthwhile balls, or near the end (on the way
 * to the next ball when the shot is good already); else the first ball of the short route, or the full FLOWER, with the
 * best value per second; else PARK (endgame) or SCAN, which looks where balls should be.
 * Runs on the caller's thread: bounded and allocation-free.
 */
public final class RulePlanner implements TaskPlanner {
    /** Robot capacity (G407). */
    public static final int CAPACITY = 4;
    /** No new pickup from this count on. */
    public static final int COLLECT_UNTIL = Integer.getInteger("collectUntil", CAPACITY);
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
    /** With balls aboard, a pickup may add at most this much time per free place (s) [est]. */
    public static final double MAX_DETOUR_S = 2.0;
    /** A route goes on to a ball at most this far from the last one (m) [est]. */
    static final double CHAIN_M = 1.2;
    /** The speed between the balls of a route (m/s) [est]. */
    static final double CHAIN_MPS = 0.9;
    /** Driving back and shooting after a route: what makes a fuller load worth more (s) [est]. */
    static final double CYCLE_S = 3.0;
    /** A FLOWER pull from the staging point to its last ball (s) [est]. */
    static final double PULL_S = 5.0;
    /** The staging point's distance from the FLOWER axis: outside the dock's own line-up point (m). */
    static final double FLOWER_STAGE_M = 0.65;
    /** A FLOWER with a robot this close is left alone (m) [est]. */
    static final double FLOWER_ROBOT_M = 0.9;
    /** A full FLOWER (POLLEN). */
    static final double FLOWER_FULL = 3.5;
    /** No pull that could still run when the FLOWERs unlock, plus this (s). */
    static final double FLOWER_LOCK_PAD_S = 3.0;
    /**
     * Where to look for balls (RED, m): the place to stand, the spot to look at, and its weight [est]. They face outward,
     * so the HIVE stays behind the robot, in the middle of the turret camera's travel. In order: our GARDEN, our wall
     * FLOWER, the LOADING ZONE, their GARDEN, their wall FLOWER, and the audience FLOWER.
     */
    private static final double[][] LOOK = {
            {1.0, 0.6, 0.33, 0.07, 1.5},
            {0.6, 1.8, FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, 1.0},
            {1.0, 3.0, 0.18, 2.72, 1.5},
            {2.6, 3.0, 3.33, 3.59, 1.0},
            {3.0, 1.8, FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, 1.0},
            {2.6, 0.6, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M, 1.0}};
    /** This close to the place to stand, the look is over: the robot never has to stop (m). */
    static final double LOOK_TOL_M = 0.35;
    /** A look point that cannot be reached is given up after this (s). */
    static final double LOOK_BOX_S = 6.0;
    /** A look point is worth no more after this long (s). */
    static final double LOOK_AGE_S = 30.0;
    /** The spill lies this far from the HIVE's middle (m), and is the first place to look for this long (s) [est]. */
    static final double SPILL_OUT_M = 0.775;
    static final double SPILL_LOOK_S = 10.0;
    /** Shooting time per ball (s) [est]. */
    public static final double SHOT_S = 0.6;
    /** Points per ball in our CELL (Table 10-2). */
    public static final double CELL_PTS = 2.0;
    /** Half the intake mouth plus a NECTAR's radius and some room (m) [est]. */
    static final double OPPONENT_LANE_M = 0.28;
    /** A ball this close to the capture line comes aboard (m): half the intake mouth less some pose error [est]. */
    static final double MOUTH_HALF_M = 0.14;
    /** Two balls closer than this give no useful direction (m). */
    static final double LANE_MIN_M = 0.15;
    private int laneBalls;
    static final boolean P0 = Boolean.getBoolean("p0");
    static final boolean P1 = Boolean.getBoolean("p1");
    static final boolean P2 = Boolean.getBoolean("p2");
    static final boolean P3 = Boolean.getBoolean("p3");
    static final boolean P4 = Boolean.getBoolean("p4");
    static final boolean P5 = Boolean.getBoolean("p5");
    /** Both balls of a row lie this close to one wall (m). */
    static final double WALL_ROW_M = 0.15;
    /** Our side this far off the wall on a drive along it (m). */
    static final double WALL_GAP_M = 0.006;
    /** The roller's half width (m; CAD): what a drive along a wall still takes. */
    static final double WALL_MOUTH_M = 0.1986;
    private boolean wallRow;
    static final boolean P7 = Boolean.getBoolean("p7");
    static final double P2_LEFT_S = Double.parseDouble(System.getProperty("p2Left", "40"));
    /** The balls still fall for this long after a TIP shows (G409; s) [VERIFY: film a first tip]. */
    static final double SPILL_WAIT_S = SpillFallZone.FALL_S;
    /** A TIP is worth this many balls in the CELL (Table 10-2: 20 against 2). */
    static final double TIP_BALLS = 10.0;
    /** A NECTAR's weight toward a TIP, in POLLEN ({@link CellCount}). */
    static final double NECTAR_EQ = (double) CellCount.NECTAR_THIRDS / CellCount.POLLEN_THIRDS;
    private int missing;
    private double laneEq;
    private final double[] backS = new double[WorldSnapshot.MAX_BALLS];
    private double nextX = Double.NaN;
    private double nextY;
    /** The roller still takes a ball this far behind the target (m) [est]. */
    static final double LANE_PAST_M = 0.15;
    /** Failed targets are skipped this long (s). */
    public static final double SKIP_S = 4.0;
    private static final double HIVE_GROW_M = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
    static final int MAX_SKIPS = 8;
    /**
     * The park leg starts this far out from the spot, on the straight-in line (m; {@code ForcedPark.STRAIGHT_IN_M}).
     */
    public static final double PARK_STAGE_M = 0.30;
    /** The park is due when the time left is under the park drive plus this (s) [est]. */
    public static final double PARK_LEAD_S = Double.parseDouble(System.getProperty("PARK_LEAD_S", "1.5"));
    /** The park is due at this time left at the latest (s) [est]. */
    public static final double PARK_MIN_LEFT_S = Double.parseDouble(System.getProperty("PARK_MIN_LEFT_S", "5.0"));
    /** The straight-in and settle after the staging point (s) [est]. */
    public static final double PARK_FINISH_S = 2.0;
    /** A blocked park spot stays out of the choice this long (s) [est]. */
    public static final double PARK_BLOCK_S = 6.0;
    /** A robot closer than this to our footprint on a park spot takes it (m) [est]: the avoider would keep us out. */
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
    private IntentHints hints;
    /** Extra clearance from the grown HIVE box for a score spot (the pose jitters while the turret settles). */
    static final double SPOT_HIVE_PAD_M = 0.05;
    private final double[] spotPose = new double[3];
    private final double[] parkBlockedUntil = new double[ParkSpots.COUNT];
    private int parkSpot = ParkSpots.MID;
    private double failedAtS = Double.NEGATIVE_INFINITY;
    /** Balls aboard if the posted pickup takes its whole lane. */
    /** Balls aboard that the count may miss after a pickup [fit to the sim; MEASURE]. */
    static final int HIDDEN = 2;
    private int laneHeld;
    private int lastHeld;
    private boolean shotGood;
    private double pickScore;
    /** After the up side turns over, the next CELL is the up CELL itself, settling, for this long (s) [est]. */
    static final double FLIP_SETTLE_S = 3.0;
    /** The next CELL out of reach this long: go where it can be reached (s) [est]. */
    static final double UNREACH_S = 0.3;
    /** The same once our count for this CELL was wrong: by then a TIP would have shown (s; CellCount.TIP_SHOWS_S and the flight). */
    static final double NO_TIP_S = 2.8;
    private boolean wasNext;
    private boolean countWrong;
    static final double LOOK_OTHER_S = 8.0;
    private boolean aimUp;
    private double flipS = Double.NEGATIVE_INFINITY;
    private double unreachS = Double.NaN;
    private double lookOtherUntilS = Double.NEGATIVE_INFINITY;
    private boolean nextSide;
    private boolean otherSide;
    private final boolean[] routed = new boolean[WorldSnapshot.MAX_BALLS];
    private final boolean[] flowerChecked = new boolean[WorldView.FLOWERS];
    private final boolean[] flowerDone = new boolean[WorldView.FLOWERS];
    private final double[] axis = new double[2];
    private final double[] lookedS = new double[LOOK.length];
    private int look = -1;
    private double lookSinceS;
    private boolean sideKnown;
    private boolean lastUpAudience;
    private double tipS = Double.NEGATIVE_INFINITY;
    /** The look point beside the newest spill, or -1. */
    private int tipLook = -1;

    public RulePlanner(LegTimes legs, ShotSpots spots) {
        this.legs = legs;
        this.spots = spots;
        Arrays.fill(lookedS, Double.NEGATIVE_INFINITY);
    }

    /** The shot from here and at this speed is good: the next SHOOT may drive on to the next ball. */
    public void shotGood(boolean good) {
        shotGood = good;
    }

    /**
     * Each loop: which side of the HIVE the score spots are on. It is the up CELL's, except while the shot already aims at
     * the CELL that comes up next and cannot reach it from here, and after {@link #lookFromOtherSide}.
     */
    public void aim(boolean upIsAudience, boolean nextCell, boolean feasible, double tS) {
        if (upIsAudience != aimUp) {
            aimUp = upIsAudience;
            flipS = tS;
            lookOtherUntilS = Double.NEGATIVE_INFINITY;
            countWrong = false;
        }
        if (wasNext && !nextCell && tS - flipS >= FLIP_SETTLE_S) {
            countWrong = true; // the TIP we counted on did not come
        }
        wasNext = nextCell;
        if (!nextCell || tS - flipS < FLIP_SETTLE_S) {
            nextSide = false;
            unreachS = Double.NaN;
        } else if (feasible) {
            unreachS = Double.NaN;
        } else if (Double.isNaN(unreachS)) {
            unreachS = tS;
        } else if (tS - unreachS > (countWrong ? NO_TIP_S : UNREACH_S)) {
            nextSide = true;
        }
        otherSide = nextSide || tS < lookOtherUntilS;
    }

    /**
     * No HIVE tag in view from here: the believed up CELL may be wrong. Score from the other side for a while; when that
     * side shows none either, go back to the believed one.
     */
    public void lookFromOtherSide(double tS) {
        lookOtherUntilS = tS < lookOtherUntilS ? Double.NEGATIVE_INFINITY : tS + LOOK_OTHER_S;
    }

    /** The score spots are on the side away from the CELL believed up. */
    public boolean otherSide() {
        return otherSide;
    }

    /** This FLOWER ({@code WorldView.FLOWER_*}) is known: a camera checked it in this TeleOp, or AUTO left it alone. */
    public void flowerChecked(int f, boolean checked) {
        flowerChecked[f] = checked;
    }

    /** This FLOWER was pulled, or the pull failed: not again this match. */
    public void flowerDone(int f) {
        flowerDone[f] = true;
    }

    public boolean isFlowerDone(int f) {
        return flowerDone[f];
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
        laneHeld = 0;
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
        result.horizon = horizon;
        result.fallback = true;
        Task t = result.first;
        t.clear();
        // balls that touch count as one at S1: after a pickup believe what lay in the lane too (G407)
        if (w.heldCount == 0 || w.heldCount < lastHeld) {
            laneHeld = 0; // shots went out: the count is good again
        }
        lastHeld = w.heldCount;
        watchTip(w);
        // the pickup runs to the end of its lane, so its missing balls are still out there; but two that go in together
        // can count as one
        laneHeld = Math.min(laneHeld, w.heldCount + HIDDEN);
        int held = Math.max(w.heldCount, laneHeld);
        boolean late = timeLeftS <= PARK_MIN_LEFT_S + SHOT_S;
        // After a failed task while holding, score first: a jammed or blocked pickup must not strand the balls.
        boolean recentFail = held >= CAPACITY - 1 && w.tS - failedAtS < SKIP_S;
        missing = P2 && timeLeftS < P2_LEFT_S && !w.midTip && !w.tipDue ? missing(w, held) : -1;
        boolean collect = held < COLLECT_UNTIL && !(missing == 0 && held > 0) && !late && !recentFail && pickBall(w, held, t);
        if (collect) {
            double toSpot = t.durationS + bestSpot(w, t.xM, t.yM, t.headingRad, null);
            // The time the pickup adds on the way to the score spot; and the balls must still be shot before the park.
            collect = (held == 0 || missing > 0 && missing <= 2
                    || !(toSpot - bestSpot(w, w.xM, w.yM, w.headingRad, null) > MAX_DETOUR_S * (CAPACITY - held)))
                    && timeLeftS - toSpot - SHOT_S * (held + t.count) > PARK_MIN_LEFT_S;
        }
        boolean flower = held == 0 && !late && pickFlower(w, collect ? pickScore : 0.0, t);
        if (collect && !flower) {
            laneHeld = Math.min(CAPACITY, held + laneBalls);
        }
        if (!collect && held > 0) {
            t.clear();
            boolean roll = shotGood && !late && w.tS - failedAtS >= SKIP_S && pickBall(w, 0, t);
            if (roll) {
                t.targetId = -1;
                t.onTheMove = true;
            }
            if (P7 && !roll) {
                Task n = next;
                n.clear();
                if (pickBall(w, 0, n)) {
                    nextX = n.xM;
                    nextY = n.yM;
                }
            }
            boolean spot = roll || bestSpot(w, w.xM, w.yM, w.headingRad, t) < Double.POSITIVE_INFINITY;
            nextX = Double.NaN;
            if (spot) {
                t.kind = TaskKind.SHOOT;
                t.count = held;
                t.expectedPts = held * CELL_PTS;
            } else {
                lookAround(w, t);
            }
        } else if (!collect && !flower) {
            t.clear();
            if (late) {
                t.kind = TaskKind.PARK;
            } else {
                lookAround(w, t); // balls may still roll out or come from the player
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
        if (t.kind != TaskKind.SCAN) {
            look = -1; // the next search starts from where this task ends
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
        parkPose(a, spot, spotPose);
        int n = Math.min(w.robotCount(), WorldView.MAX_ROBOTS);
        for (int r = 0; r < n; r++) {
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

    /** A TIP turns the up side over: the CELL that was up has just spilled. */
    private void watchTip(WorldSnapshot w) {
        if (sideKnown && w.ourUpIsAudience != lastUpAudience) {
            tipS = w.tS;
            // the ring's places beside our HIVE: red's are at low x
            tipLook = alliance == Alliance.RED ? (lastUpAudience ? 0 : 2) : (lastUpAudience ? 2 : 0);
            look = -1;
        }
        sideKnown = true;
        lastUpAudience = w.ourUpIsAudience;
    }

    /**
     * SCAN: drive to the look point with the most to find per second, turning the camera on the way
     * ({@link BasicTaskExecution}). The newest spill comes first.
     */
    private void lookAround(WorldSnapshot w, Task t) {
        boolean blue = alliance == Alliance.BLUE;
        double size = FieldFrames.SIZE_M;
        if (look >= 0) {
            double sx = blue ? size - LOOK[look][0] : LOOK[look][0];
            double sy = blue ? size - LOOK[look][1] : LOOK[look][1];
            if (StrictMath.hypot(sx - w.xM, sy - w.yM) < LOOK_TOL_M || w.tS - lookSinceS > LOOK_BOX_S) {
                lookedS[look] = w.tS;
                if (look == tipLook) {
                    tipLook = -1;
                }
                look = -1;
            }
        }
        boolean spill = tipLook >= 0 && w.tS - tipS < SPILL_LOOK_S;
        if (P0 && spill && falling(w)) {
            // no search goes toward the spill until the balls are down (G409)
            look = -1;
            t.clear();
            t.kind = TaskKind.SCAN;
            t.xM = w.xM;
            t.yM = w.yM;
            t.headingRad = w.headingRad;
            return;
        }
        if (look < 0) {
            double best = -1.0;
            for (int i = 0; i < LOOK.length; i++) {
                double sx = blue ? size - LOOK[i][0] : LOOK[i][0];
                double sy = blue ? size - LOOK[i][1] : LOOK[i][1];
                double score = Math.min(LOOK_AGE_S, w.tS - lookedS[i]) * LOOK[i][4]
                        / (1.0 + legs.legTimeS(w.xM, w.yM, w.headingRad, sx, sy, w.headingRad, false));
                if (spill ? i == tipLook : score > best) {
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
        if (spill && look == tipLook) {
            atX = blue ? FieldConfig.HIVE_BLUE_CENTER_X_M : FieldConfig.HIVE_RED_CENTER_X_M;
            atY = FieldFrames.HALF_M + (w.ourUpIsAudience ? SPILL_OUT_M : -SPILL_OUT_M);
        }
        t.headingRad = StrictMath.atan2(atY - t.yM, atX - t.xM);
    }

    /**
     * The best full FLOWER worth more per second than {@code ballScore} into {@code t}: the staging point, square to it.
     * Our own two count only once a camera has checked them in this TeleOp or AUTO's carry says it left them alone: AUTO
     * pulls them, and without a carry TeleOp starts with every FLOWER believed full.
     */
    private boolean pickFlower(WorldSnapshot w, double ballScore, Task t) {
        int pick = -1;
        double pickBack = 0.0;
        double best = ballScore;
        if (!w.flowerToolOk) {
            return false;
        }
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            if (flowerDone[f] || w.flowerState[f] != FlowerState.FULL.ordinal() || !(w.flowerPollen[f] >= FLOWER_FULL)
                    || f <= WorldView.FLOWER_OUR_REAR && !flowerChecked[f]) {
                continue;
            }
            stage(f);
            boolean taken = skipped(approachX, approachY, w.tS);
            for (int r = 0; r < w.robotCount; r++) {
                taken |= StrictMath.hypot(w.robotX[r] - axis[0], w.robotY[r] - axis[1]) < FLOWER_ROBOT_M;
            }
            double time = legs.legTimeS(w.xM, w.yM, w.headingRad, approachX, approachY, approachH, false) + PULL_S;
            double back = back(w, approachX, approachY, -1, CAPACITY);
            double score = FLOWER_FULL / (time + back);
            if (!taken && score > best
                    && timeLeftS - time > RuleGuards.FLOWER_UNLOCK_LEFT_S + FLOWER_LOCK_PAD_S) {
                best = score;
                pick = f;
                pickBack = back;
            }
        }
        if (pick < 0) {
            return false;
        }
        stage(pick);
        t.clear();
        t.kind = TaskKind.FLOWER_PULL;
        t.targetId = pick;
        t.xM = approachX;
        t.yM = approachY;
        t.headingRad = approachH;
        t.count = CAPACITY;
        t.expectedPts = CAPACITY * CELL_PTS;
        t.durationS = FLOWER_FULL / best - pickBack;
        return true;
    }

    /** The staging pose in front of FLOWER {@code f}, nose to its wall, into the approach fields. */
    private void stage(int f) {
        Assists.flowerAxis(alliance, f, axis);
        boolean side = f == WorldView.FLOWER_OUR_WALL || f == WorldView.FLOWER_THEIR_WALL;
        double nx = side ? Math.signum(axis[0] - FieldFrames.HALF_M) : 0.0;
        double ny = side ? 0.0 : Math.signum(axis[1] - FieldFrames.HALF_M);
        approachX = axis[0] - nx * FLOWER_STAGE_M;
        approachY = axis[1] - ny * FLOWER_STAGE_M;
        approachH = StrictMath.atan2(ny, nx);
    }

    /**
     * The POLLEN still missing, after those aboard, until the up CELL more likely tips than not by the fill belief;
     * 0: enough is aboard.
     */
    int missing(WorldSnapshot w, int held) {
        int aboard = CellCount.POLLEN_THIRDS * held + (CellCount.NECTAR_THIRDS - CellCount.POLLEN_THIRDS) * w.heldNectar;
        for (int n = 0;; n++) {
            double p = 0.0;
            for (int b = 0; b < WorldView.FILL_BINS; b++) {
                p += w.fillPmf[b] * HiveBelief.pTip(b + aboard + CellCount.POLLEN_THIRDS * n);
            }
            if (p >= 0.5 || n >= 8) {
                return n;
            }
        }
    }

    /** The drive from ball {@code i} back to the CELL that is shot into next, and the shots (s). */
    private double back(WorldSnapshot w, double x, double y, int i, int balls) {
        if (!P4) {
            return CYCLE_S;
        }
        double drive = i < 0 ? Double.NaN : backS[i];
        if (Double.isNaN(drive)) {
            boolean turning = w.midTip || w.tipDue;
            drive = bestSpot(w, x, y, w.headingRad, null, turning ? !w.ourUpIsAudience : w.ourUpIsAudience != otherSide);
            drive = drive < Double.POSITIVE_INFINITY ? drive : CYCLE_S;
            if (i >= 0) {
                backS[i] = drive;
            }
        }
        return drive + SHOT_S * balls;
    }

    /**
     * The balls per second of a short route that has {@code lane} balls and is at ball {@code first} after {@code time} s,
     * and goes on to the nearest next one until the robot is full, cut where it pays best.
     */
    private double routeScore(WorldSnapshot w, BallKind ours, int first, int held, double time, int lane) {
        int room = CAPACITY - held;
        double best = 0.0;
        int n = lane;
        double eq = laneEq;
        int cur = first;
        while (true) {
            double x = w.ballX[cur];
            double y = w.ballY[cur];
            int next = -1;
            double nextD2 = CHAIN_M * CHAIN_M;
            for (int j = 0; j < w.ballCount; j++) {
                BallKind k = BallKind.of(w.ballKind[j]);
                if (routed[j] || k != BallKind.POLLEN && k != ours || j != cur && !(w.ballConf[j] >= MIN_BALL_CONF)) {
                    continue;
                }
                double dx = w.ballX[j] - x;
                double dy = w.ballY[j] - y;
                double d2 = dx * dx + dy * dy;
                if (j == cur) {
                    routed[j] = true;
                } else if (d2 < nextD2 && !skipped(w.ballX[j], w.ballY[j], w.tS)) {
                    nextD2 = d2;
                    next = j;
                }
            }
            double value = !P3 ? Math.min(n, room) : n > room ? eq * room / n : eq;
            if (missing > 0 && missing <= 2 && Math.min(n, room) >= missing) {
                value += TIP_BALLS;
            }
            best = Math.max(best, value / (time + back(w, x, y, cur, Math.min(n, room))));
            if (n >= room || next < 0) {
                return best;
            }
            time += StrictMath.sqrt(nextD2) / CHAIN_MPS + PICKUP_S;
            cur = next;
            n++;
            eq += w.ballKind[next] == WorldSnapshot.KIND_POLLEN ? 1.0 : NECTAR_EQ;
        }
    }

    /** The best first pickup into {@code t}, its route's score into {@link #pickScore}; false when none. */
    private boolean pickBall(WorldSnapshot w, int held, Task t) {
        double bestScore = 0.0;
        int best = -1;
        BallKind ours = alliance == Alliance.RED ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE;
        boolean defender = hints != null && hints.defender(w.tS);
        Arrays.fill(backS, Double.NaN);
        for (int i = 0; i < w.ballCount; i++) {
            BallKind k = BallKind.of(w.ballKind[i]);
            if (k != BallKind.POLLEN && k != ours || !(w.ballConf[i] >= MIN_BALL_CONF)) {
                continue;
            }
            double bx = w.ballX[i];
            double by = w.ballY[i];
            if (skipped(bx, by, w.tS) || P0 && falling(w) && inSpill(bx, by, w.tS)) {
                continue;
            }
            double busy = 0.0;
            for (int r = 0; r < w.robotCount; r++) {
                boolean opp = TrackKind.of(w.robotKind[r]) == TrackKind.OPPONENT;
                double d = StrictMath.hypot(w.robotX[r] - bx, w.robotY[r] - by);
                if ((opp || defender) && d < CONTESTED_M) {
                    busy += CONTESTED_S;
                }
                if (d < w.robotR[r] + StaticKeepOuts.HALF_SIDE_M) {
                    busy = Double.POSITIVE_INFINITY; // under a robot
                }
            }
            if (busy == Double.POSITIVE_INFINITY) {
                continue;
            }
            // straight at it, or in line with another ball behind it (j), which the same drive takes too
            for (int j = -1; j < w.ballCount; j++) {
                wallRow = false;
                if (j < 0 ? !approach(w, bx, by, null) : !lane(w, ours, i, j)) {
                    continue;
                }
                double more = j < 0 ? 0.0 : StrictMath.hypot(w.ballX[j] - bx, w.ballY[j] - by);
                if (opponentNectarNear(w, ours, bx + more * StrictMath.cos(approachH), by + more * StrictMath.sin(approachH))) {
                    continue;
                }
                // along a wall the balls lie at the mouth's edge: count the lane from the drive line, not toward the ball
                double lineX = wallRow && Math.abs(StrictMath.sin(approachH)) > 0.5 ? approachX : bx;
                double lineY = wallRow && Math.abs(StrictMath.cos(approachH)) > 0.5 ? approachY : by;
                double mouth = wallRow ? WALL_MOUTH_M : MOUTH_HALF_M;
                int all = laneCount(w, ours, lineX, lineY, more, OPPONENT_LANE_M);
                if (!P1 && held + all > CAPACITY) {
                    continue;
                }
                double time = legs.legTimeS(w.xM, w.yM, w.headingRad, approachX, approachY, approachH, false) + PICKUP_S
                        + busy + more / CHAIN_MPS;
                Arrays.fill(routed, false);
                int sure = laneCount(w, ours, lineX, lineY, more, mouth);
                laneEq = Math.max(1, sure); // none sure counts as one POLLEN
                if (sure > 0) {
                    laneEq = 0.0;
                    for (int k2 = 0; k2 < w.ballCount; k2++) {
                        laneEq += !routed[k2] ? 0.0 : w.ballKind[k2] == WorldSnapshot.KIND_POLLEN ? 1.0 : NECTAR_EQ;
                    }
                }
                double score = routeScore(w, ours, j < 0 ? i : j, held, time, Math.max(1, sure));
                if (score > bestScore) {
                    bestScore = score;
                    best = i;
                    t.xM = approachX;
                    t.yM = approachY;
                    t.headingRad = approachH;
                    t.durationS = time;
                    t.laneM = more;
                    // never plan to control a fifth ball (G407), and fetch only what a TIP is short of
                    t.count = Math.min(Math.max(1, sure), CAPACITY - held);
                    if (missing > 0 && missing <= 2) {
                        t.count = Math.min(t.count, missing);
                    }
                    laneBalls = Math.max(1, all);
                }
            }
        }
        if (best < 0) {
            return false;
        }
        pickScore = bestScore;
        t.kind = TaskKind.COLLECT_SEEN;
        t.targetId = best;
        t.expectedPts = CELL_PTS * t.count;
        return true;
    }

    /**
     * The approach pose for a drive through ball {@code i} on to ball {@code j}; false when they are too close or too far
     * apart, or the drive would touch a wall, a FLOWER, or the HIVE.
     */
    private boolean lane(WorldSnapshot w, BallKind ours, int i, int j) {
        BallKind k = BallKind.of(w.ballKind[j]);
        double dx = w.ballX[j] - w.ballX[i];
        double dy = w.ballY[j] - w.ballY[i];
        double d = StrictMath.hypot(dx, dy);
        if (j == i || k != BallKind.POLLEN && k != ours || !(w.ballConf[j] >= MIN_BALL_CONF) || !(d > LANE_MIN_M && d < CHAIN_M)) {
            return false;
        }
        if (P5 && wallLane(w, i, j, dx, dy)) {
            return true;
        }
        double ux = dx / d;
        double uy = dy / d;
        approachX = w.ballX[i] - ux * APPROACH_M;
        approachY = w.ballY[i] - uy * APPROACH_M;
        approachH = StrictMath.atan2(uy, ux);
        double endX = w.ballX[j] - ux * (StaticKeepOuts.HALF_SIDE_M - THROUGH_M);
        double endY = w.ballY[j] - uy * (StaticKeepOuts.HALF_SIDE_M - THROUGH_M);
        return laneClear(approachX, approachY) && laneClear(0.5 * (approachX + endX), 0.5 * (approachY + endY))
                && laneClear(endX, endY);
    }

    /** Two balls along one wall: drive beside the wall, our side just off it, the mouth's edge over the balls. */
    private boolean wallLane(WorldSnapshot w, int i, int j, double dx, double dy) {
        double lo = FieldConfig.FIELD_RAIL_INSET_M;
        double hi = FieldFrames.SIZE_M - lo;
        for (int axis = 0; axis < 2; axis++) {
            double[] at = axis == 0 ? w.ballX : w.ballY;
            for (int side = 0; side < 2; side++) {
                double edge = side == 0 ? lo : hi;
                if (!(Math.abs(at[i] - edge) < WALL_ROW_M && Math.abs(at[j] - edge) < WALL_ROW_M)) {
                    continue;
                }
                double line = edge + (side == 0 ? 1.0 : -1.0) * (StaticKeepOuts.HALF_SIDE_M + WALL_GAP_M);
                double u = Math.signum(axis == 0 ? dy : dx);
                double back = APPROACH_M;
                double past = StaticKeepOuts.HALF_SIDE_M - THROUGH_M;
                double sx = axis == 0 ? line : w.ballX[i] - u * back;
                double sy = axis == 0 ? w.ballY[i] - u * back : line;
                double ex = axis == 0 ? line : w.ballX[j] - u * past;
                double ey = axis == 0 ? w.ballY[j] - u * past : line;
                if (u == 0.0 || !wallClear(sx, sy) || !wallClear(0.5 * (sx + ex), 0.5 * (sy + ey)) || !wallClear(ex, ey)) {
                    return false;
                }
                approachX = sx;
                approachY = sy;
                approachH = axis == 0 ? u * 0.5 * StrictMath.PI : u > 0.0 ? 0.0 : StrictMath.PI;
                wallRow = true;
                return true;
            }
        }
        return false;
    }

    /** A robot square to the walls fits here, clear of the FLOWERs that stand against them. */
    private static boolean wallClear(double x, double y) {
        double r = StaticKeepOuts.HALF_SIDE_M + ShotSpots.FLOWER_KEEP_OUT_M;
        return StaticKeepOuts.insideField(x, y, StaticKeepOuts.HALF_SIDE_M)
                && StrictMath.hypot(x - FieldConfig.FLOWER_RED_WALL_AXIS_X_M, y - FieldConfig.FLOWER_RED_WALL_AXIS_Y_M) > r
                && StrictMath.hypot(x - FieldConfig.FLOWER_REAR_AXIS_X_M, y - FieldConfig.FLOWER_REAR_AXIS_Y_M) > r
                && StrictMath.hypot(x - FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, y - FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M) > r
                && StrictMath.hypot(x - FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, y - FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M) > r;
    }

    /** The turned robot fits here. */
    private static boolean laneClear(double x, double y) {
        return ShotSpots.isClear(x, y);
    }

    /** Our balls within {@code half} of the capture lane, from the approach pose to just past {@code more} beyond the ball. */
    private int laneCount(WorldSnapshot w, BallKind ours, double bx, double by, double more, double half) {
        double lx = bx - approachX;
        double ly = by - approachY;
        double len = StrictMath.hypot(lx, ly);
        int n = 0;
        for (int j = 0; j < w.ballCount; j++) {
            BallKind k = BallKind.of(w.ballKind[j]);
            double ahead = ((w.ballX[j] - approachX) * lx + (w.ballY[j] - approachY) * ly) / len;
            double side = Math.abs((w.ballX[j] - approachX) * ly - (w.ballY[j] - approachY) * lx) / len;
            boolean in = (k == BallKind.POLLEN || k == ours) && ahead > 0.0 && ahead < len + more + LANE_PAST_M && side < half;
            routed[j] = in;
            n += in ? 1 : 0;
        }
        return n;
    }

    /** G408: an opponent NECTAR lies in the capture lane from the approach pose to the ball. */
    private boolean opponentNectarNear(WorldSnapshot w, BallKind ours, double bx, double by) {
        double lx = bx - approachX;
        double ly = by - approachY;
        double len2 = lx * lx + ly * ly;
        for (int j = 0; j < w.ballCount; j++) {
            BallKind k = BallKind.of(w.ballKind[j]);
            if (k == ours || k != BallKind.NECTAR_RED && k != BallKind.NECTAR_BLUE) {
                continue;
            }
            double f = len2 > 1e-9 ? ((w.ballX[j] - approachX) * lx + (w.ballY[j] - approachY) * ly) / len2 : 1.0;
            f = Math.max(0.0, Math.min(1.0, f));
            if (StrictMath.hypot(w.ballX[j] - approachX - f * lx, w.ballY[j] - approachY - f * ly) < OPPONENT_LANE_M) {
                return true;
            }
        }
        return false;
    }

    /** A CELL is tipping or just did: its balls are still in the air (G409). */
    private boolean falling(WorldSnapshot w) {
        double since = w.tS - tipS;
        return since < SPILL_WAIT_S || w.midTip && !(since < CellCount.NEXT_CELL_S);
    }

    /** On the floor under the CELL that spills: the one still up before the flip, the other one after it. */
    private boolean inSpill(double x, double y, double tS) {
        boolean audience = lastUpAudience != (tS - tipS < SPILL_WAIT_S);
        double cx = alliance == Alliance.BLUE ? FieldConfig.HIVE_BLUE_CENTER_X_M : FieldConfig.HIVE_RED_CENTER_X_M;
        double cy = FieldFrames.HALF_M + (audience ? -FieldConfig.HIVE_AIM_OUT_M : FieldConfig.HIVE_AIM_OUT_M);
        return StrictMath.hypot(x - cx, y - cy) < SpillFallZone.RADIUS_M;
    }

    private final Task next = new Task();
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

    /** The fastest free score spot from (x, y, h), written into {@code t} when given; returns its drive time (+inf: none). */
    private double bestSpot(WorldSnapshot w, double x, double y, double h, Task t) {
        return bestSpot(w, x, y, h, t, w.ourUpIsAudience != otherSide);
    }

    private double bestSpot(WorldSnapshot w, double x, double y, double h, Task t, boolean audienceUp) {
        spots.setAudienceUp(audienceUp);
        spots.update(alliance);
        double best = Double.POSITIVE_INFINITY;
        double bestCost = Double.POSITIVE_INFINITY;
        int pick = -1;
        boolean faceClaimed = hints != null && hints.partnerFace(w.tS);
        for (int i = 0; i < ShotSpots.COUNT; i++) {
            if (!spots.usable(i) || faceClaimed && i == 1 || skipped(spots.x(i), spots.y(i), w.tS)
                    || StaticKeepOuts.hiveDistance(spots.x(i), spots.y(i), 0.0) < HIVE_GROW_M + SPOT_HIVE_PAD_M) {
                continue;                                  // The turn at the spot sweeps the half diagonal.
            }
            double time = legs.legTimeS(x, y, h, spots.x(i), spots.y(i), spots.heading(i), false);
            for (int r = 0; r < w.robotCount; r++) {
                double d = StrictMath.hypot(w.robotX[r] - spots.x(i), w.robotY[r] - spots.y(i));
                if (d < StaticKeepOuts.HALF_SIDE_M + w.robotR[r] + SPOT_BUSY_M) {
                    time += w.robotStationaryS[r] > 0.5 ? SPOT_BUSY_STILL_S : SPOT_BUSY_MOVING_S;
                }
            }
            // and the drive on from the spot to the next ball
            double cost = Double.isNaN(nextX) ? time
                    : time + legs.legTimeS(spots.x(i), spots.y(i), spots.heading(i), nextX, nextY, spots.heading(i), false);
            if (cost < bestCost) {
                bestCost = cost;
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
