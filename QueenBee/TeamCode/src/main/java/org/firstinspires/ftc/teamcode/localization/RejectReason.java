package org.firstinspires.ftc.teamcode.localization;

/**
 * Every reason a localization source is refused, a frame is demoted, or a drive hold is raised. The {@link #code}s are
 * fixed, so old logs still read: never reuse or change one. Blocks: 1xx odometry, 15x hub IMU, 2xx tags, 3xx walls,
 * 4xx contact anchors, 5xx the pinned estimator (500 plus its decision code), 6xx trips and drive holds.
 */
public enum RejectReason {
    NONE(0, Kind.NONE, null),

    // Odometry
    ODOM_NOT_READY(101, Kind.ODOMETRY, null),
    /** A failed CRC. */
    ODOM_BAD_READ(102, Kind.ODOMETRY, null),
    /** NaN or infinite x, y, heading, or velocity. */
    ODOM_NAN(103, Kind.ODOMETRY, null),
    /** Exactly (0, 0, 0) while the last good pose was elsewhere. */
    ODOM_ZERO(104, Kind.ODOMETRY, null),
    /** Farther or faster than the robot can move. */
    ODOM_JUMP(105, Kind.ODOMETRY, null),
    /** A heading change with still pods: logged only, never a refusal. */
    ODOM_GYRO_ONLY_TURN(106, Kind.ODOMETRY, null),

    // Hub IMU: the sample is refused and the cross-check is off until the IMU recovers
    /** Yaw bit-identical for many samples while the Pinpoint turns. */
    IMU_FROZEN(151, Kind.IMU, null),
    /** The identity quaternion (the SDK's fallback). */
    IMU_IDENTITY(152, Kind.IMU, null),
    /** Yaw exactly 0 after being elsewhere. */
    IMU_ZERO(153, Kind.IMU, null),
    /** A jump faster than the robot's top turn rate allows. */
    IMU_JUMP(154, Kind.IMU, null),

    // Tags, in gate order; the first that fails is logged
    TAGS_DISABLED(200, Kind.TAG, null),
    LL_DISCONNECTED(201, Kind.TAG, null),
    WRONG_PIPELINE(202, Kind.TAG, null),
    NO_TAGS(203, Kind.TAG, null),
    DUPLICATE(204, Kind.TAG, null),
    /** Too old, older than the history, or captured after it was read. */
    STALE(205, Kind.TAG, null),
    /** The turret or lift zero is unknown, or the Expansion Hub is lost. */
    CAMERA_POSE_UNKNOWN(206, Kind.TAG, null),
    ROBOT_TILTED(207, Kind.TAG, null),
    /** An ID outside 30 to 45. */
    UNKNOWN_TAG(208, Kind.TAG, null),
    /** No confident tilt state for that tag's HIVE. */
    HIVE_STATE_UNKNOWN(209, Kind.TAG, null),
    /** That HIVE is mid-tip, or its tags fit neither tilt state. */
    TAG_ON_MOVING_CELL(210, Kind.TAG, null),
    /** Not the target CELL while a shot is armed. */
    NOT_GOAL_TAG(211, Kind.TAG, null),
    /** Camera yaw rate over the limit. */
    TURNING_TOO_FAST(212, Kind.TAG, null),
    /** Turret rate over the limit, or a recent turret reversal (backlash). */
    TURRET_MOVING_TOO_FAST(213, Kind.TAG, null),
    MOVING_TOO_FAST(214, Kind.TAG, null),
    TOO_FAR(215, Kind.TAG, null),
    RESIDUAL_TOO_BIG(216, Kind.TAG, null),
    /** The solved pitch error is too big for its prior. */
    PITCH_SOLVE_OFF(217, Kind.TAG, null),
    OUT_OF_BOUNDS(218, Kind.TAG, null),
    /** The FULL-mode heading is off the odometry heading: the frame is used in XY mode, not dropped. */
    HEADING_JUMP(219, Kind.TAG, null),
    /** Over the chi-square limit. */
    TAG_INCONSISTENT(220, Kind.TAG, null),

    // Walls, per face, in gate order
    WALLS_DISABLED(301, Kind.WALL, null),
    SENSOR_DISCONNECTED(302, Kind.WALL, null),
    SENSOR_TIMEOUT(303, Kind.WALL, null),
    /** The same raw value while the predicted range changed. */
    STUCK(304, Kind.WALL, null),
    OUT_OF_RANGE(305, Kind.WALL, null),
    NOT_SQUARE(306, Kind.WALL, null),
    NOT_NEAR_WALL(307, Kind.WALL, null),
    CONE_HITS_CORNER(308, Kind.WALL, null),
    CONE_HITS_FIELD_ELEMENT(309, Kind.WALL, null),
    WALL_MOVING_TOO_FAST(310, Kind.WALL, null),
    TOO_FEW_SAMPLES(311, Kind.WALL, null),
    NOT_STEADY(312, Kind.WALL, null),
    BLOCKED(313, Kind.WALL, null),
    READ_THROUGH(314, Kind.WALL, null),
    /** Median innovation beyond the +/-30 mm gate. */
    OUTSIDE_GATE(315, Kind.WALL, null),
    INCONSISTENT(316, Kind.WALL, null),
    STILL_REPEAT(317, Kind.WALL, null),

    // Contact anchors
    NOT_STALLED(401, Kind.ANCHOR, null),
    NOT_AT_STATION(402, Kind.ANCHOR, null),
    HEADING_OFF(403, Kind.ANCHOR, null),
    ALREADY_FIRED(404, Kind.ANCHOR, null),
    ANCHORS_DISABLED(405, Kind.ANCHOR, null),

    // The pinned estimator's gates; the name is its reasonName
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

    // Trips and drive holds
    /** Too many refused odometry readings. */
    ODOM_UNRELIABLE(601, Kind.HOLD, null),
    /** Not READY for too long, or a pod fault. */
    PINPOINT_LOST(602, Kind.HOLD, null),
    /** HeadingCheck tripped in AUTO. */
    HEADING_DISAGREE(603, Kind.HOLD, null),
    /** No clean READY reading matching the seed in time after START. */
    START_POSE_NOT_SEEN(604, Kind.HOLD, null),
    /** Turning in place with no command for it. */
    SPIN_WATCHDOG(605, Kind.HOLD, null),
    /** The Pinpoint heading is in doubt and nothing confirmed it. */
    HEADING_SUSPECT(606, Kind.HOLD, null),
    /** START pressed: waiting for a clean READY reading. */
    START_WAITING(607, Kind.HOLD, null),
    /** After a Pinpoint loss, trust is not back yet. */
    POSE_UNTRUSTED(608, Kind.HOLD, null),
    GATE_ODOM(611, Kind.HOLD, null),
    GATE_GYRO(612, Kind.HOLD, null),
    GATE_TURNING_AT_REST(613, Kind.HOLD, null),
    GATE_HEADING_OFF(614, Kind.HOLD, null),
    GATE_IMU_DISAGREE(615, Kind.HOLD, null),
    GATE_TAG_DISAGREE(616, Kind.HOLD, null);

    /** Which source or rule a reason belongs to. */
    public enum Kind { NONE, ODOMETRY, IMU, TAG, WALL, ANCHOR, ESTIMATOR, HOLD }

    private static final int EST_CODE_BASE = 500;
    private static final RejectReason[] BY_ESTIMATOR = new RejectReason[14];

    static {
        for (RejectReason r : values()) {
            if (r.kind == Kind.ESTIMATOR) {
                BY_ESTIMATOR[r.code - EST_CODE_BASE] = r;
            }
        }
    }

    /** The fixed log code. */
    public final int code;
    public final Kind kind;
    /** For an EST_ reason, the {@code KineticPoseEstimator.reasonName} it maps from; null otherwise. */
    public final String estimatorName;

    RejectReason(int code, Kind kind, String estimatorName) {
        this.code = code;
        this.kind = kind;
        this.estimatorName = estimatorName;
    }

    /** True for a reading the source refused (not a demotion, not a logged-only note, not a hold). */
    public boolean isRefusal() {
        return this != NONE && this != HEADING_JUMP && this != ODOM_GYRO_ONLY_TURN && kind != Kind.HOLD;
    }

    /** The EST_ reason for a {@code KineticPoseEstimator} decision code; null for ACCEPTED (0) or an unknown code. */
    public static RejectReason fromEstimator(int estimatorCode) {
        return estimatorCode >= 0 && estimatorCode < BY_ESTIMATOR.length ? BY_ESTIMATOR[estimatorCode] : null;
    }
}
