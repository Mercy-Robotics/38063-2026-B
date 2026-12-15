package org.firstinspires.ftc.teamcode.localization;

/**
 * What the auto-spin guards tell {@code QbLocalizer} and the gates each loop (M3-PLAN.md G1). {@code Robot}'s step 5 runs
 * {@code OdometryGuard}, {@code TiltWatch}, {@code GyroGuard}, {@code PinpointSetup}, and {@code HeadingCheck} into this
 * object, then {@code QbLocalizer.update}, then {@code StartAssert}, {@code HeadingGate}, and {@code SpinWatchdog}
 * (LOCALIZATION.md 4 order: the guards read only inputs and their own state). Plain fields, no allocation;
 * {@link #beginLoop} clears the per-loop ones, and the state fields ({@link #gyroState}, {@link #tiltState},
 * {@link #headingMode}, {@link #startState}) keep their value until their owner writes them. Frame F and the Pinpoint
 * frame as named, SI units.
 * <p>
 * The 6.6.8 events raised this loop are bits of {@link #events} ({@code EVT_*}); {@code Robot} sends them to
 * {@code Alerts} and the short {@code QB-AUTO} text log.
 */
public final class LocSignals {
    /** Where the START re-assert stands (6.6.4). */
    public enum StartState {
        /** Not started (INIT, TeleOp). */
        IDLE,
        /** START pressed: waiting for a clean READY reading (zero drive power). */
        WAITING,
        /** A clean reading matched the seed; {@code T} re-taken. A path may start from the next loop. */
        ASSERTED,
        /** No clean, matching reading within START_ASSERT_MAX_S: START_POSE_NOT_SEEN and the hold. */
        NOT_SEEN
    }

    // --- 6.6.8 events (one bit each; several may be raised in one loop).
    public static final long EVT_GYRO_ZERO_START = 1L;
    public static final long EVT_GYRO_ZERO_DONE = 1L << 1;
    public static final long EVT_GYRO_DRIFT = 1L << 2;
    public static final long EVT_GYRO_REFUSED = 1L << 3;
    public static final long EVT_ROBOT_MOVED_AFTER_SEED = 1L << 4;
    public static final long EVT_PINPOINT_RESTART_SUSPECT = 1L << 5;
    public static final long EVT_PINPOINT_RESTARTED = 1L << 6;
    public static final long EVT_PINPOINT_CONFIG_FAILED = 1L << 7;
    public static final long EVT_PINPOINT_FW = 1L << 8;
    /** An OdometryGuard refusal this loop (the reason is {@link #odomReason}, the raw reading is in the Inputs). */
    public static final long EVT_ODOM_REFUSED = 1L << 9;
    public static final long EVT_ODOM_RESET = 1L << 10;
    public static final long EVT_HEADING_SUSPECT = 1L << 11;
    public static final long EVT_START_ASSERTED = 1L << 12;
    public static final long EVT_START_POSE_NOT_SEEN = 1L << 13;
    public static final long EVT_AUTO_HOLD = 1L << 14;
    public static final long EVT_HEADING_DISAGREE = 1L << 15;
    public static final long EVT_SPIN_WATCHDOG = 1L << 16;
    /** An IMU health refusal this loop (the reason is {@link #imuReason}). */
    public static final long EVT_IMU_REFUSED = 1L << 17;
    public static final long EVT_DRIVE_NAN = 1L << 18;
    public static final long EVT_ODOM_UNRELIABLE = 1L << 19;
    public static final long EVT_PINPOINT_LOST = 1L << 20;
    public static final long EVT_PINPOINT_BACK = 1L << 21;
    public static final long EVT_HEADING_SOURCE_IMU = 1L << 22;
    public static final long EVT_EST_FOLD_MISSED = 1L << 23;
    public static final long EVT_EST_STARVED = 1L << 24;
    /** The number of event bits in use. */
    public static final int EVENT_COUNT = 25;

    private static final String[] EVENT_NAMES = {
            "GYRO_ZERO_START", "GYRO_ZERO_DONE", "GYRO_DRIFT", "GYRO_REFUSED", "ROBOT_MOVED_AFTER_SEED",
            "PINPOINT_RESTART_SUSPECT", "PINPOINT_RESTARTED", "PINPOINT_CONFIG_FAILED", "PINPOINT_FW", "ODOM_REFUSED",
            "ODOM_RESET", "HEADING_SUSPECT", "START_ASSERTED", "START_POSE_NOT_SEEN", "AUTO_HOLD", "HEADING_DISAGREE",
            "SPIN_WATCHDOG", "IMU_REFUSED", "DRIVE_NAN", "ODOM_UNRELIABLE", "PINPOINT_LOST", "PINPOINT_BACK",
            "HEADING_SOURCE_IMU", "EST_FOLD_MISSED", "EST_STARVED"};

    // --- OdometryGuard (6.6.3).
    /** This loop's Pinpoint reading passed the guard. */
    public boolean odomAccepted;
    /** Why it was refused (NONE when accepted; ODOM_GYRO_ONLY_TURN is logged with an accepted reading). */
    public RejectReason odomReason = RejectReason.NONE;
    /**
     * The odometry pose to use this loop, Pinpoint frame (m, rad): the accepted reading, or the last good one held while
     * refused (the coast of 6.2; Pedro sees this pose, never the refused one).
     */
    public double odomXM;
    public double odomYM;
    public double odomHeadingRad;
    /** A Pinpoint reset was confirmed this loop (3 agreeing READY readings, or a {@code resetCount} change). */
    public boolean resetSeen;
    /** 5 refusals in a row or ODOM_FAULT_WINDOW of 20: ODOM_UNRELIABLE. */
    public boolean odomUnreliable;

    // --- GyroGuard (6.6.1) and PinpointSetup (6.6.2).
    public GyroState gyroState = GyroState.WAITING_STILL;
    /** Settings written and read back (or the Pinpoint not yet configured). */
    public boolean pinpointConfigured;

    // --- TiltWatch (6.5).
    public TiltState tiltState = TiltState.LEVEL;
    public double tiltRad;
    public double tiltRateRadPerS;
    /** 0 to 1: the odometry noise factor for {@code PoseUncertainty.predict} (0 when level). */
    public double tiltFactor;
    /** The IMU is read every loop now. */
    public boolean imuBurst;
    /** TiltWatch wants a burst next loop (to {@code ImuOutputs.burstRequested}). */
    public boolean burstWanted;

    // --- HeadingCheck (6.4).
    /** PINPOINT, or IMU after a TeleOp trip (no switching back). */
    public PoseState.HeadingSource headingMode = PoseState.HeadingSource.PINPOINT;
    /** The hub IMU passed the health rules on its last sample. */
    public boolean imuHealthy;
    /** Why the last IMU sample was refused (NONE when healthy). */
    public RejectReason imuReason = RejectReason.NONE;
    /** A fresh, healthy IMU sample this loop: in IMU mode, a heading-only update {@code z = imuYawRad + imuOffsetRad}. */
    public boolean imuHeadingFresh;
    /** The IMU yaw of that sample (rad, the IMU's own zero). */
    public double imuYawRad;
    /** {@code c_imu}: the IMU-to-field offset saved at the last agreeing check (rad). */
    public double imuOffsetRad;
    /** HeadingCheck wants the fast heading slot (AUTO running or IMU mode; to {@code ImuOutputs.fastHeading}). */
    public boolean fastHeadingWanted;
    /** The Pinpoint heading is SUSPECT (6.6.7). */
    public boolean headingSuspect;

    // --- Trips and the hold (6.6.3 to 6.6.6).
    /** The trip raised this loop (NONE if none). */
    public RejectReason tripReason = RejectReason.NONE;
    /** AUTO must hold (exactly 0 drive power): latched by the gates until the end of AUTO. */
    public boolean hold;
    /** Why ({@code RejectReason.Kind.HOLD}), NONE otherwise. */
    public RejectReason holdReason = RejectReason.NONE;

    // --- StartAssert (6.6.4).
    public StartState startState = StartState.IDLE;

    // --- 6.6.8.
    /** The events raised this loop ({@code EVT_*} bits). */
    public long events;

    /** Step 5 start: clears the per-loop fields (the state fields and the latched hold are kept). */
    public void beginLoop() {
        odomAccepted = false;
        odomReason = RejectReason.NONE;
        resetSeen = false;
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
        burstWanted = false;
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

    /** Raises an event this loop. */
    public void raise(long event) {
        events |= event;
    }

    /** True if the event was raised this loop. */
    public boolean raised(long event) {
        return (events & event) != 0L;
    }

    /**
     * Latches the hold for a reason (the first reason is kept until {@link #reset}): {@code hold}, {@code holdReason},
     * and the AUTO_HOLD event on the loop it starts.
     */
    public void latchHold(RejectReason reason) {
        if (!hold) {
            hold = true;
            holdReason = reason;
            raise(EVT_AUTO_HOLD);
        }
    }

    /** The 6.6.8 name of event bit {@code bit} (0 to {@link #EVENT_COUNT} - 1), or null. */
    public static String eventName(int bit) {
        return bit >= 0 && bit < EVENT_COUNT ? EVENT_NAMES[bit] : null;
    }
}
