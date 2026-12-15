package org.firstinspires.ftc.teamcode.shot;

/**
 * Every reason the fire gate refuses (SHOT-PHYSICS.md 12.4; ARCHITECTURE.md 9.4 plus VERIFY_STALE and UNCALIBRATED): 26
 * names, each with a fixed {@code int} code (its bit in {@link FireReasons}) that never changes once logged. Look a
 * code up with {@link #of} (no {@code values()} clone, so no allocation).
 */
public enum FireReason {
    /** ShotSolution.feasible false; the sub-reason is the first NoShotReason bit. */
    NO_SOLUTION(0),
    /** P(make) under the mode's threshold. */
    MISS_TOO_BIG(1),
    /** Observer speed outside the band of the target, or the observer input older than one loop (never the setpoint). */
    WHEEL_NOT_AT_SPEED(2),
    /** Turret error over the on-target pair (enter, stay), or the needed turret rate over its limit. */
    TURRET_OFF_TARGET(3),
    /** Pitch or roll over the limit, or the IMU tilt sample missing or stale (fails closed). */
    TILTED(4),
    /** Pitch or roll rate over the limit in the window, or an empty or short rate history while the IMU is fast. */
    ROCKING(5),
    /** The solution sits within the margin of a turret soft limit. */
    TURRET_CLAMPED(6),
    /** Hood feedback off the target, missing, or the stall-release flag set. */
    HOOD_OFF_TARGET(7),
    /** Turret zero not valid. */
    ZERO_INVALID(8),
    /** Fix age over FIX_MAX_AGE_S, or only an untrusted pose and no camera aim (sub-reason POSE_UNTRUSTED). */
    NO_RECENT_FIX(9),
    /** Chassis or radial speed over the SOTM limit. */
    TOO_FAST(10),
    /** Yaw rate over the SOTM limit. */
    TURNING_TOO_FAST(11),
    /** Acceleration over the SOTM limit. */
    ACCEL_TOO_HIGH(12),
    /** Lift moving, or its state unknown. */
    LIFT_MOVING(13),
    /** No ball at the gate (sub-reason TYPE_UNKNOWN for an untyped ball whose two piece checks do not both pass). */
    NO_BALL_STAGED(14),
    /** Our HIVE is tipping or settling. */
    HIVE_TIPPING(15),
    /** Release point outside the field, or the robot outside its legal shooting area. */
    OUTSIDE_ENVELOPE(16),
    /** The last loop overran the hard limit. */
    LOOP_OVERRUN(17),
    /** A practice surface rebuild is running. */
    SURFACE_REBUILDING(18),
    /** The Expansion Hub link is lost. */
    EH_LOST(19),
    /** The gate crank faulted, or its state is unknown (fails closed until M5). */
    GATE_FAULT(20),
    /** Battery under the shot floor. */
    LOW_BATTERY(21),
    /** Driver veto held: always wins. */
    HOLD_FIRE(22),
    /** G410 before the unlock (the lob or FLOWER_PATH_CONFLICT), G417 (not our up CELL), G403 and G404 windows. */
    RULE_LOCK(23),
    /** Only with a verify lane: the result too old or not matching the current solution. */
    VERIFY_STALE(24),
    /** Calibration stage under C2 for AUTO_SCORE and AUTO, the lob bench gate unrecorded, or the ring depth unmeasured. */
    UNCALIBRATED(25);

    /** The number of reasons. */
    public static final int COUNT = 26;

    private static final FireReason[] BY_CODE = values();

    /** The log code (and the bit index in {@link FireReasons}). */
    public final int code;

    FireReason(int code) {
        this.code = code;
    }

    /** The reason of a code, or null. Allocation-free. */
    public static FireReason of(int code) {
        return code >= 0 && code < COUNT ? BY_CODE[code] : null;
    }

    /** This reason's bit. */
    public long bit() {
        return 1L << code;
    }
}
