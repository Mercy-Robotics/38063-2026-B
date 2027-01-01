package org.firstinspires.ftc.teamcode.shot;

/** Every reason the fire gate refuses. The codes are logged and are bit indexes: never renumber. */
public enum FireReason {
    /** The sub-reason is the first {@link NoShotReason} bit. */
    NO_SOLUTION(0),
    MISS_TOO_BIG(1),
    /** Measured speed off target or stale; never judged from the setpoint. */
    WHEEL_NOT_AT_SPEED(2),
    TURRET_OFF_TARGET(3),
    /** Over the limit, or the tilt sample missing or stale. */
    TILTED(4),
    ROCKING(5),
    TURRET_CLAMPED(6),
    HOOD_OFF_TARGET(7),
    ZERO_INVALID(8),
    /** Fix too old, or an untrusted pose and no camera aim. */
    NO_RECENT_FIX(9),
    TOO_FAST(10),
    TURNING_TOO_FAST(11),
    ACCEL_TOO_HIGH(12),
    LIFT_MOVING(13),
    NO_BALL_STAGED(14),
    HIVE_TIPPING(15),
    /** The release point is outside the field, or the robot is outside its legal shooting area. */
    OUTSIDE_ENVELOPE(16),
    LOOP_OVERRUN(17),
    SURFACE_REBUILDING(18),
    EH_LOST(19),
    GATE_FAULT(20),
    LOW_BATTERY(21),
    HOLD_FIRE(22),
    /** G410 before the unlock, G417, G403, and G404. */
    RULE_LOCK(23),
    /** Only with a verify lane. */
    VERIFY_STALE(24),
    /** Stage under C2 for AUTO_SCORE and AUTO, the lob bench test not passed, or the ring depth unmeasured. */
    UNCALIBRATED(25),
    /** At this lift height and battery the column throws the ball short of the wheels. */
    FEED_SHORT(26);

    public static final int COUNT = 27;

    private static final FireReason[] BY_CODE = values();

    public final int code;

    FireReason(int code) {
        this.code = code;
    }

    /** Null for an unknown code. */
    public static FireReason of(int code) {
        return code >= 0 && code < COUNT ? BY_CODE[code] : null;
    }

    public long bit() {
        return 1L << code;
    }
}
