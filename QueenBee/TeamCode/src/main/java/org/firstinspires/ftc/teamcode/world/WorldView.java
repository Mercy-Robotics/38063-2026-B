package org.firstinspires.ftc.teamcode.world;

/**
 * The read-only face of the world model. Positions are field meters, times match seconds; no accessor allocates. Read it on
 * the loop thread only: the planner copies what it needs into its own snapshot.
 */
public interface WorldView {
    /** Ball tracks held at most. */
    int MAX_BALLS = 48;
    /** Robot tracks held at most (partner and two opponents). */
    int MAX_ROBOTS = 3;
    /** A webcam frame older than this (s) does not show what is there now. */
    double FRAME_FRESH_S = 0.5;
    /** FLOWERs on the field. */
    int FLOWERS = 4;
    /** Occupancy grid cells per side (6 in cells on the manual's 144 in field). */
    int GRID_N = 24;
    /** Fill table bins: 0 to 10 POLLEN-equivalents in thirds. */
    int FILL_BINS = 31;

    /** FLOWER indices, relative to our alliance. */
    int FLOWER_OUR_WALL = 0;
    int FLOWER_OUR_REAR = 1;
    int FLOWER_THEIR_WALL = 2;
    int FLOWER_THEIR_REAR = 3;

    /** Ball source ids ({@link #ballSource}). */
    int SOURCE_SEEN = 0;
    int SOURCE_PRIOR_GARDEN = 1;
    int SOURCE_PRIOR_SPILL = 2;
    int SOURCE_PRIOR_PARTNER_DROP = 3;
    int SOURCE_PRIOR_WALL_ROW = 4;
    int SOURCE_PRIOR_LOADING_ZONE = 5;

    /** Group shape ids ({@link #ballGroupShape}). */
    int GROUP_SINGLE = 0;
    int GROUP_LANE = 1;
    int GROUP_CLUSTER = 2;

    // balls
    int ballCount();

    double ballXM(int i);

    double ballYM(int i);

    BallKind ballKind(int i);

    /** The chance the ball is still there, 0 to 1. */
    double ballConf(int i);

    /** Position sigma (m). */
    double ballSigmaM(int i);

    int ballSource(int i);

    /** Group id (balls of one group share it; -1 = none). */
    int ballGroup(int i);

    int ballGroupShape(int i);

    double ballLastSeenS(int i);

    // robots
    int robotCount();

    double robotXM(int i);

    double robotYM(int i);

    double robotVxMps(int i);

    double robotVyMps(int i);

    /** Keep-out radius of the robot itself (half-diagonal, m), before our own size or sigma is added. */
    double robotRadiusM(int i);

    double robotSigmaM(int i);

    TrackKind robotKind(int i);

    double robotConf(int i);

    /** Time the track has been still (s); a parked defender becomes a hard keep-out. */
    double robotStationaryS(int i);

    // grid
    /** Occupancy of cell (ix, iy), 0 to 1 (static elements masked out). */
    double occupancy(int ix, int iy);

    // HIVE (our HIVE's up CELL)
    boolean ourUpIsAudience();

    /** The fill table of our up CELL: P(fill = bin / 3 POLLEN-equivalents). */
    double fillPmf(int bin);

    boolean midTip();

    long allianceTips();

    // FLOWERs
    FlowerState flowerState(int f);

    double flowerPollenMean(int f);

    /** A camera check confirmed this FLOWER recently (FRESH). */
    boolean flowerFresh(int f);

    double flowerLastCheckS(int f);

    /**
     * How far FLOWER {@code key} (field order: red wall, rear, blue wall, audience) stands from its drawn place in the
     * robot's pose, along x and y (m); 0 until the camera has measured it.
     */
    default double flowerShiftXM(int key) {
        return 0.0;
    }

    default double flowerShiftYM(int key) {
        return 0.0;
    }
    /** TeleOp: our AUTO ended with this FLOWER untouched and believed full. */
    boolean flowerLeftByAuto(int f);

    // partner and bookkeeping
    PartnerPreset partnerPreset();

    /** Bumped on every change the planner cares about (a re-plan trigger). */
    long worldVersion();

    /** Age of the newest webcam frame used (s; infinite when none). */
    double frameAgeS();

    /** Where our own robot has just driven. */
    SweptGround swept();
}
