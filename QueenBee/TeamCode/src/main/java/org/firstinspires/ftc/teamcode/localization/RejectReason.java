package org.firstinspires.ftc.teamcode.localization;

/**
 * Every reason a localization source is refused, demoted, or a drive hold is raised (LOCALIZATION.md 6.4, 6.6.3, 6.6.5,
 * 6.6.6, 8.6, 9.3, 10.2, and 7.4 for the estimator's own gates). Each name has a fixed {@link #code} for the log: codes
 * never change once released (a new name gets a new code), so an old log still reads. {@link #fromCode} and
 * {@link #fromEstimator} allocate nothing.
 * <p>
 * Code blocks: 0 none; 1xx odometry ({@code OdometryGuard}); 15x hub IMU health ({@code HeadingCheck}); 2xx tags
 * ({@code TagUpdate}); 3xx walls ({@code WallUpdate}); 4xx contact anchors; 5xx the pinned {@code KineticPoseEstimator}
 * (500 plus its decision code); 6xx trips and drive holds (the hold flag in {@code PoseState}).
 * <p>
 * Two spec names collide: MOVING_TOO_FAST is both a tag gate (8.6) and a wall gate (9.3); the wall one is
 * {@link #WALL_MOVING_TOO_FAST} here. {@link #HEADING_JUMP} is a demotion (the frame is used in XY mode), not a refusal.
 */
public enum RejectReason {
    /** Nothing refused. */
    NONE(0, Kind.NONE, null),

    // --- Odometry (6.6.3): refused before history, health, or the estimator sees the reading.
    /** Status is not READY. */
    ODOM_NOT_READY(101, Kind.ODOMETRY, null),
    /** Status is FAULT_BAD_READ (a failed CRC). */
    ODOM_BAD_READ(102, Kind.ODOMETRY, null),
    /** NaN or infinite x, y, heading, or velocity. */
    ODOM_NAN(103, Kind.ODOMETRY, null),
    /** Exactly (0, 0, 0) while the last good pose was elsewhere (a reset only once 6.2 confirms it). */
    ODOM_ZERO(104, Kind.ODOMETRY, null),
    /** Farther than the top speed allows, or turned faster than ODOM_MAX_TURN_DPS (a reset only once confirmed). */
    ODOM_JUMP(105, Kind.ODOMETRY, null),
    /** A heading change with no pod motion over 1 s while still: logged only [B], evidence for C1, never a refusal. */
    ODOM_GYRO_ONLY_TURN(106, Kind.ODOMETRY, null),

    // --- Hub IMU health (6.4): the sample is refused and the cross-check is off until the IMU recovers.
    /** Yaw bit-identical for 10 samples while the Pinpoint turns more than 5 deg. */
    IMU_FROZEN(151, Kind.IMU, null),
    /** The identity quaternion (the SDK's fallback). */
    IMU_IDENTITY(152, Kind.IMU, null),
    /** Yaw exactly 0 after being elsewhere. */
    IMU_ZERO(153, Kind.IMU, null),
    /** A jump faster than the robot's top turn rate allows. */
    IMU_JUMP(154, Kind.IMU, null),

    // --- Tags (8.6), in gate order; the first that fails is logged.
    /** {@code QbTuning.Loc.TAGS_ENABLED} is false (the M3 switch). */
    TAGS_DISABLED(200, Kind.TAG, null),
    LL_DISCONNECTED(201, Kind.TAG, null),
    WRONG_PIPELINE(202, Kind.TAG, null),
    NO_TAGS(203, Kind.TAG, null),
    DUPLICATE(204, Kind.TAG, null),
    /** Capture age over the limit, older than the history, or captured after it was read (L7). */
    STALE(205, Kind.TAG, null),
    /** Turret zero INVALID, lift zero UNKNOWN, or EH_LOST. */
    CAMERA_POSE_UNKNOWN(206, Kind.TAG, null),
    /** Tilt over TILT_TAG_MAX_DEG, or TILT_UNKNOWN. */
    ROBOT_TILTED(207, Kind.TAG, null),
    /** An ID outside 30 to 45 (that tag is dropped). */
    UNKNOWN_TAG(208, Kind.TAG, null),
    /** HiveModel has no confident tilt state for that tag's HIVE. */
    HIVE_STATE_UNKNOWN(209, Kind.TAG, null),
    /** That HIVE is mid-tip, or its tags fit neither tilt state. */
    TAG_ON_MOVING_CELL(210, Kind.TAG, null),
    /** [B] Other tags dropped while a shot is armed and the target CELL's tags are in view. */
    NOT_GOAL_TAG(211, Kind.TAG, null),
    /** Camera yaw rate in the field over the limit (window maximum, L4). */
    TURNING_TOO_FAST(212, Kind.TAG, null),
    /** Turret rate over the limit (window maximum), or a turret reversal in the hold time. */
    TURRET_MOVING_TOO_FAST(213, Kind.TAG, null),
    /** Robot speed over the limit at capture. */
    MOVING_TOO_FAST(214, Kind.TAG, null),
    TOO_FAR(215, Kind.TAG, null),
    RESIDUAL_TOO_BIG(216, Kind.TAG, null),
    /** The solved pitch error over PITCH_SOLVE_OFF_K times its prior (L7). */
    PITCH_SOLVE_OFF(217, Kind.TAG, null),
    OUT_OF_BOUNDS(218, Kind.TAG, null),
    /** [B] FULL mode heading off the odometry heading: the frame is demoted to XY mode, not dropped. */
    HEADING_JUMP(219, Kind.TAG, null),
    /** [C] d2 over the chi-square limit; built, off (TAG_D2_GATE_ENABLED). */
    TAG_INCONSISTENT(220, Kind.TAG, null),

    // --- Walls (9.3), per face, in gate order.
    WALLS_DISABLED(301, Kind.WALL, null),
    SENSOR_DISCONNECTED(302, Kind.WALL, null),
    /** [B] Front REV 2m {@code didTimeoutOccur()}. */
    SENSOR_TIMEOUT(303, Kind.WALL, null),
    /** [B] The same raw value for the stuck time while the predicted range changed. */
    STUCK(304, Kind.WALL, null),
    OUT_OF_RANGE(305, Kind.WALL, null),
    NOT_SQUARE(306, Kind.WALL, null),
    NOT_NEAR_WALL(307, Kind.WALL, null),
    CONE_HITS_CORNER(308, Kind.WALL, null),
    CONE_HITS_FIELD_ELEMENT(309, Kind.WALL, null),
    /** 9.3 MOVING_TOO_FAST (renamed: the tag gate has the same name). */
    WALL_MOVING_TOO_FAST(310, Kind.WALL, null),
    TOO_FEW_SAMPLES(311, Kind.WALL, null),
    NOT_STEADY(312, Kind.WALL, null),
    BLOCKED(313, Kind.WALL, null),
    READ_THROUGH(314, Kind.WALL, null),
    /** Median innovation beyond the user's +/-30 mm gate. */
    OUTSIDE_GATE(315, Kind.WALL, null),
    INCONSISTENT(316, Kind.WALL, null),
    STILL_REPEAT(317, Kind.WALL, null),

    // --- Contact anchors (10.2).
    NOT_STALLED(401, Kind.ANCHOR, null),
    NOT_AT_STATION(402, Kind.ANCHOR, null),
    HEADING_OFF(403, Kind.ANCHOR, null),
    ALREADY_FIRED(404, Kind.ANCHOR, null),
    /** Anchors off, or the FLOWER dock while SHOVEL-SPEC-v2 is unapproved (FLOWER_DOCK_ENABLED false, G8). */
    ANCHORS_DISABLED(405, Kind.ANCHOR, null),

    // --- The pinned estimator's gates (7.4): 500 plus KineticPoseEstimator's decision code; the name is its reasonName.
    EST_NO_TAGS(501, Kind.ESTIMATOR, "noTags"),
    EST_STALE(502, Kind.ESTIMATOR, "stale"),
    EST_TOO_OLD_FOR_BUFFER(503, Kind.ESTIMATOR, "tooOldForBuffer"),
    EST_OUT_OF_ORDER(504, Kind.ESTIMATOR, "outOfOrder"),
    EST_JUMP(505, Kind.ESTIMATOR, "jump"),
    EST_SPINNING(506, Kind.ESTIMATOR, "spinning"),
    EST_MOVING(507, Kind.ESTIMATOR, "moving"),
    EST_LOW_AREA(508, Kind.ESTIMATOR, "lowArea"),
    EST_TAG_NOT_ALLOWED(509, Kind.ESTIMATOR, "tagNotAllowed"),
    EST_HIGH_STDDEV(510, Kind.ESTIMATOR, "highStdDev"),
    EST_OUT_OF_FIELD(511, Kind.ESTIMATOR, "outOfField"),
    EST_RATE_LIMIT(512, Kind.ESTIMATOR, "rateLimit"),
    EST_DISABLED(513, Kind.ESTIMATOR, "disabled"),

    // --- Trips and drive holds (6.2, 6.6.3 to 6.6.7): AUTO holds with exactly 0 drive power (G11).
    /** 5 refusals in a row, or ODOM_FAULT_WINDOW of the last 20 loops (6.6.3). */
    ODOM_UNRELIABLE(601, Kind.HOLD, null),
    /** Not READY for over 0.5 s, or a pod fault (6.2). */
    PINPOINT_LOST(602, Kind.HOLD, null),
    /** HeadingCheck tripped in AUTO (6.6.6, README R-SPIN-1). */
    HEADING_DISAGREE(603, Kind.HOLD, null),
    /** No clean READY reading matching the seed within START_ASSERT_MAX_S (6.6.4). */
    START_POSE_NOT_SEEN(604, Kind.HOLD, null),
    /** Turning in place with no command for it (6.6.6). */
    SPIN_WATCHDOG(605, Kind.HOLD, null),
    /** The Pinpoint heading is SUSPECT after a restart and nothing confirmed it (6.6.7). */
    HEADING_SUSPECT(606, Kind.HOLD, null),
    /** START pressed: waiting for a clean READY reading to re-assert the start pose (6.6.4 steps 1 and 2). */
    START_WAITING(607, Kind.HOLD, null),
    /** After a Pinpoint loss, trust is not yet back to LOCKED or COASTING (6.2 "paths resume only at ..."). */
    POSE_UNTRUSTED(608, Kind.HOLD, null),
    // HeadingGate (6.6.5): the six fail reasons.
    GATE_ODOM(611, Kind.HOLD, null),
    GATE_GYRO(612, Kind.HOLD, null),
    GATE_TURNING_AT_REST(613, Kind.HOLD, null),
    GATE_HEADING_OFF(614, Kind.HOLD, null),
    GATE_IMU_DISAGREE(615, Kind.HOLD, null),
    GATE_TAG_DISAGREE(616, Kind.HOLD, null);

    /** Which source or rule a reason belongs to. */
    public enum Kind { NONE, ODOMETRY, IMU, TAG, WALL, ANCHOR, ESTIMATOR, HOLD }

    /** The first estimator code ({@code KineticPoseEstimator.NO_TAGS}) and the code offset of the EST_ block. */
    public static final int EST_FIRST = 1;
    public static final int EST_LAST = 13;
    public static final int EST_CODE_BASE = 500;

    /** The fixed log code. */
    public final int code;
    /** The source or rule. */
    public final Kind kind;
    /** For an EST_ reason, the pinned {@code KineticPoseEstimator.reasonName} it maps from; null otherwise. */
    public final String estimatorName;

    private static final RejectReason[] VALUES = values();
    private static final int MAX_CODE = 700;
    private static final RejectReason[] BY_CODE = new RejectReason[MAX_CODE];

    static {
        for (RejectReason r : VALUES) {
            if (r.code < 0 || r.code >= MAX_CODE || BY_CODE[r.code] != null) {
                throw new IllegalStateException("RejectReason code clash or out of range: " + r);
            }
            BY_CODE[r.code] = r;
        }
    }

    RejectReason(int code, Kind kind, String estimatorName) {
        this.code = code;
        this.kind = kind;
        this.estimatorName = estimatorName;
    }

    /** True for {@link #HEADING_JUMP}: the frame is demoted to XY mode (position kept, heading held), not dropped. */
    public boolean isDemotion() {
        return this == HEADING_JUMP;
    }

    /** True for the reasons that hold the drive in AUTO (exactly 0 power, PedroBridge refuses with HOLD). */
    public boolean isHold() {
        return kind == Kind.HOLD;
    }

    /** True for a reading the source refused (not NONE, not a demotion, not a logged-only note, not a hold). */
    public boolean isRefusal() {
        return this != NONE && !isDemotion() && this != ODOM_GYRO_ONLY_TURN && kind != Kind.HOLD;
    }

    /** The reason with this log code, or null for an unknown code. */
    public static RejectReason fromCode(int code) {
        return code >= 0 && code < MAX_CODE ? BY_CODE[code] : null;
    }

    /**
     * The EST_ reason for a {@code KineticPoseEstimator} decision code: null for ACCEPTED (0), {@link #NONE} is never
     * returned; a code outside the pinned 1 to 13 returns null.
     */
    public static RejectReason fromEstimator(int estimatorCode) {
        if (estimatorCode < EST_FIRST || estimatorCode > EST_LAST) {
            return null;
        }
        return BY_CODE[EST_CODE_BASE + estimatorCode];
    }
}
