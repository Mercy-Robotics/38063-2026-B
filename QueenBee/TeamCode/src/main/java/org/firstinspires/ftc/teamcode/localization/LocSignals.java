package org.firstinspires.ftc.teamcode.localization;

/**
 * What the auto-spin guards tell {@code QbLocalizer} and the AUTO gates each loop. {@link #beginLoop} clears the per-loop
 * fields; the state fields keep their value until their owner writes them. SI units. The events raised this loop are bits
 * of {@link #events}.
 */
public final class LocSignals {
    /** Where the START re-assert stands. */
    public enum StartState {
        /** Not started (INIT, TeleOp). */
        IDLE,
        /** Waiting for a clean READY reading, with zero drive power. */
        WAITING,
        /** A clean reading matched the seed: a path may start from the next loop. */
        ASSERTED,
        /** No such reading in time: AUTO holds. */
        NOT_SEEN
    }

    // The bit layout is fixed: the log names bits by position.
    public static final long EVT_GYRO_ZERO_START = 1L;
    public static final long EVT_GYRO_ZERO_DONE = 1L << 1;
    public static final long EVT_GYRO_DRIFT = 1L << 2;
    public static final long EVT_GYRO_REFUSED = 1L << 3;
    public static final long EVT_ROBOT_MOVED_AFTER_SEED = 1L << 4;
    public static final long EVT_PINPOINT_RESTART_SUSPECT = 1L << 5;
    public static final long EVT_PINPOINT_RESTARTED = 1L << 6;
    public static final long EVT_PINPOINT_CONFIG_FAILED = 1L << 7;
    public static final long EVT_PINPOINT_FW = 1L << 8;
    public static final long EVT_ODOM_REFUSED = 1L << 9;
    public static final long EVT_ODOM_RESET = 1L << 10;
    public static final long EVT_HEADING_SUSPECT = 1L << 11;
    public static final long EVT_START_ASSERTED = 1L << 12;
    public static final long EVT_START_POSE_NOT_SEEN = 1L << 13;
    public static final long EVT_AUTO_HOLD = 1L << 14;
    public static final long EVT_HEADING_DISAGREE = 1L << 15;
    public static final long EVT_SPIN_WATCHDOG = 1L << 16;
    public static final long EVT_IMU_REFUSED = 1L << 17;
    public static final long EVT_DRIVE_NAN = 1L << 18;
    public static final long EVT_ODOM_UNRELIABLE = 1L << 19;
    public static final long EVT_PINPOINT_LOST = 1L << 20;
    public static final long EVT_PINPOINT_BACK = 1L << 21;
    public static final long EVT_HEADING_SOURCE_IMU = 1L << 22;
    public static final long EVT_EST_FOLD_MISSED = 1L << 23;
    public static final long EVT_EST_STARVED = 1L << 24;
    public static final int EVENT_COUNT = 25;

    private static final String[] EVENT_NAMES = {
            "GYRO_ZERO_START", "GYRO_ZERO_DONE", "GYRO_DRIFT", "GYRO_REFUSED", "ROBOT_MOVED_AFTER_SEED",
            "PINPOINT_RESTART_SUSPECT", "PINPOINT_RESTARTED", "PINPOINT_CONFIG_FAILED", "PINPOINT_FW", "ODOM_REFUSED",
            "ODOM_RESET", "HEADING_SUSPECT", "START_ASSERTED", "START_POSE_NOT_SEEN", "AUTO_HOLD", "HEADING_DISAGREE",
            "SPIN_WATCHDOG", "IMU_REFUSED", "DRIVE_NAN", "ODOM_UNRELIABLE", "PINPOINT_LOST", "PINPOINT_BACK",
            "HEADING_SOURCE_IMU", "EST_FOLD_MISSED", "EST_STARVED"};

    // OdometryGuard
    public boolean odomAccepted;
    /** Why it was refused (ODOM_GYRO_ONLY_TURN comes with an accepted reading). */
    public RejectReason odomReason = RejectReason.NONE;
    /** The accepted reading, or the last good one held while refused (Pinpoint frame). */
    public double odomXM;
    public double odomYM;
    public double odomHeadingRad;
    /** A Pinpoint reset was confirmed this loop. */
    public boolean resetSeen;
    /** That reset can be the robot's own INIT gyro zero, taken on a still robot: the pose is as good as before it. */
    public boolean ownInitZero;
    public boolean odomUnreliable;

    // GyroGuard and PinpointSetup
    public GyroState gyroState = GyroState.WAITING_STILL;
    /** Settings written and read back. */
    public boolean pinpointConfigured;

    // TiltWatch
    public TiltState tiltState = TiltState.LEVEL;
    public double tiltRad;
    public double tiltRateRadPerS;
    /** The odometry noise factor, 0 (level) to 1. */
    public double tiltFactor;
    /** The IMU is read every loop now. */
    public boolean imuBurst;

    // HeadingCheck
    /** IMU after a TeleOp trip (no switching back). */
    public PoseState.HeadingSource headingMode = PoseState.HeadingSource.PINPOINT;
    /** The hub IMU passed the health rules on its last sample. */
    public boolean imuHealthy;
    /** Why the last IMU sample was refused (NONE when healthy). */
    public RejectReason imuReason = RejectReason.NONE;
    /** A fresh, healthy IMU sample this loop in IMU mode: the heading is {@code imuYawRad + imuOffsetRad}. */
    public boolean imuHeadingFresh;
    /** The yaw of that sample (the IMU's own zero). */
    public double imuYawRad;
    /** The IMU-to-field offset taken at the seed and at the full tag fits since. */
    public double imuOffsetRad;
    /** On a trip: how far the Pinpoint and the IMU disagree. */
    public double headingDoubtRad;
    /** AUTO is running, or IMU mode is on. */
    public boolean fastHeadingWanted;
    /** The Pinpoint heading is in doubt. */
    public boolean headingSuspect;

    // Trips and the hold
    /** The trip raised this loop. */
    public RejectReason tripReason = RejectReason.NONE;
    /** AUTO must hold with exactly 0 drive power; latched until {@link #reset}. */
    public boolean hold;
    public RejectReason holdReason = RejectReason.NONE;

    public StartState startState = StartState.IDLE;

    /** The {@code EVT_*} bits raised this loop. */
    public long events;

    /** Clears the per-loop fields. */
    public void beginLoop() {
        odomAccepted = false;
        odomReason = RejectReason.NONE;
        resetSeen = false;
        ownInitZero = false;
        imuHeadingFresh = false;
        tripReason = RejectReason.NONE;
        events = 0L;
    }

    /** A new OpMode: everything back to its default. */
    public void reset() {
        beginLoop();
        odomXM = 0.0;
        odomYM = 0.0;
        odomHeadingRad = 0.0;
        odomUnreliable = false;
        gyroState = GyroState.WAITING_STILL;
        pinpointConfigured = false;
        tiltState = TiltState.LEVEL;
        tiltRad = 0.0;
        tiltRateRadPerS = 0.0;
        tiltFactor = 0.0;
        imuBurst = false;

        headingMode = PoseState.HeadingSource.PINPOINT;
        imuHealthy = false;
        imuReason = RejectReason.NONE;
        imuYawRad = 0.0;
        imuOffsetRad = 0.0;
        fastHeadingWanted = false;
        headingSuspect = false;
        hold = false;
        holdReason = RejectReason.NONE;
        startState = StartState.IDLE;
    }

    public void raise(long event) {
        events |= event;
    }

    public boolean raised(long event) {
        return (events & event) != 0L;
    }

    /** Latches the hold; the first reason is kept, and AUTO_HOLD is raised only on the loop it starts. */
    public void latchHold(RejectReason reason) {
        if (!hold) {
            hold = true;
            holdReason = reason;
            raise(EVT_AUTO_HOLD);
        }
    }

    /** The name of event bit {@code bit}, or null. */
    public static String eventName(int bit) {
        return bit >= 0 && bit < EVENT_COUNT ? EVENT_NAMES[bit] : null;
    }
}
