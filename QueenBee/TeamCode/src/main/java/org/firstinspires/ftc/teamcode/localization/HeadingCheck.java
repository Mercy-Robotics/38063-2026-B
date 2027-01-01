package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The Pinpoint heading against the hub IMU, on each fresh IMU sample while the OpMode runs. Two rules trip it, each only
 * after agreeing checks in a row: the window check (fast faults) and the seed check (a slow drift that stays under the
 * window limit forever). An unhealthy IMU never trips it and is never followed.
 * <ul>
 *   <li>A trip in AUTO holds for the rest of AUTO.</li>
 *   <li>A trip in TeleOp switches to IMU heading mode for the rest of the OpMode: every fresh healthy sample is a heading
 *       measurement {@code imuYawRad + imuOffsetRad}, with the offset saved at the last agreeing check.</li>
 * </ul>
 */
public final class HeadingCheck {
    /** Window check trips over this plus the fraction of the IMU turn. */
    private static final double HEADING_SWITCH_RAD = Math.toRadians(5.0);
    /** Part of the IMU turn added to the window limit. */
    private static final double HEADING_SWITCH_FRAC = 0.03;
    /** Heading changes compared over this window. */
    private static final double HEADING_WINDOW_S = 2.0;
    /** Heading change since the seed, Pinpoint against IMU, that trips. */
    private static final double HEADING_SEED_TRIP_RAD = Math.toRadians(10.0);
    /** Seed checks over the limit in a row that trip. */
    private static final int HEADING_SEED_CHECKS = 3;
    /** Turns faster than this are ODOM_JUMP. */
    private static final double ODOM_MAX_TURN_DPS = 540.0; // MEASURE
    /** Bit-identical yaw samples (while the Pinpoint turns) that mean IMU_FROZEN. */
    private static final int IMU_FROZEN_SAMPLES = 10;
    /** Pinpoint turn needed during those samples. */
    private static final double IMU_FROZEN_TURN_RAD = Math.toRadians(5.0);
    /** Healthy samples before the check is on again. */
    private static final int IMU_HEALTHY_SAMPLES = 10;
    /** An unhealthy IMU is re-initialized at most this often. */
    private static final double IMU_REINIT_PERIOD_S = 2.0;

    /** Window checks in a row that trip. */
    public static final int WINDOW_CHECKS = 2;
    /** Slack on the jump rule for the IMU's own noise and stamp jitter (rad). */
    public static final double JUMP_SLACK_RAD = Math.toRadians(2.0);
    /** History ring of fresh samples: a burst gives one per loop, so 2 s at 100 Hz fits. */
    static final int RING = 256;

    /** One loop's result, filled in place. */
    public static final class Out {
        /** A check ran this loop. */
        public boolean checked;
        /** The last window limit (rad). */
        public double windowLimitRad;
        /** The last seed difference (rad). */
        public double seedDiffRad;
        /** Checks over the limit in a row. */
        public int windowOver;
        public int seedOver;
        /** The check tripped this loop. */
        public boolean tripEvent;
        /** The trip was the seed check (false: the window check). */
        public boolean tripBySeed;
        public boolean imuMode;
        /** AUTO tripped (latched for the OpMode). */
        public boolean autoTripped;
        /** Ask the IMU to re-initialize. */
        public boolean wantReinit;
        /** The seed exists, and the heading changes since it from the Pinpoint and the IMU (rad). */
        public boolean seedValid;
        public double pinpointSinceSeedRad;
        public double imuSinceSeedRad;
    }

    private final Out out = new Out();

    private final long[] ringNs = new long[RING];
    private final double[] ringPin = new double[RING];
    private final double[] ringImu = new double[RING];
    private int ringHead;
    private int ringSize;

    private boolean haveLast;
    private double lastYaw;
    private long lastYawNs;
    private int sameYaw;
    private double pinAtYawChange;
    private boolean healthy;
    private boolean everHealthy;
    private int healthyRun;
    private long lastReinitNs = Long.MIN_VALUE / 2;

    private boolean havePin;
    private double lastPinRaw;
    private double pinU;
    private boolean haveImuU;
    private double lastImuRaw;
    private double imuU;

    private boolean seedValid;
    private boolean seedPending;
    private double seedPin;
    private double seedImu;
    private int windowOver;
    private int seedOver;
    private int agreeSinceSeed;

    private boolean imuMode;
    private boolean autoTripped;
    private double imuOffset;
    private boolean offsetPending;

    public Out out() {
        return out;
    }

    public void reset() {
        ringHead = 0;
        ringSize = 0;
        haveLast = false;
        sameYaw = 0;
        healthy = false;
        everHealthy = false;
        healthyRun = 0;
        lastReinitNs = Long.MIN_VALUE / 2;
        havePin = false;
        haveImuU = false;
        seedValid = false;
        seedPending = false;
        windowOver = 0;
        seedOver = 0;
        agreeSinceSeed = 0;
        imuMode = false;
        autoTripped = false;
        imuOffset = 0.0;
        offsetPending = false;
    }

    /** The tags just set the field heading: re-takes the IMU-to-field offset from the next healthy sample. */
    public void headingFixed() {
        offsetPending = true;
    }

    /** Re-takes the seed from the next healthy sample. */
    public void setSeed() {
        seedPending = true;
    }

    /**
     * Clears the window history and re-takes the seed, so a Pinpoint reset, or the turn the IMU saw while the Pinpoint was
     * down, is not read as a disagreement.
     */
    public void restartHistory() {
        ringSize = 0;
        seedPending = true;
        windowOver = 0;
        seedOver = 0;
    }

    /** A healthy IMU confirms a SUSPECT Pinpoint heading: enough agreeing checks in a row since the last seed. */
    public boolean confirmsHeading() {
        return healthy && seedValid && agreeSinceSeed >= HEADING_SEED_CHECKS;
    }

    /** The IMU passed the health rules on its last sample. */
    public boolean imuHealthy() {
        return healthy;
    }

    /**
     * One loop.
     *
     * @param pinpointHeadingRad the heading {@code OdometryGuard} passed or held (Pinpoint frame)
     * @param pinpointValid      that heading is from an accepted reading this loop
     * @param rebase             a Pinpoint reset is expected or was confirmed: its heading step is not a turn
     * @param fieldOffsetRad     the field heading minus the Pinpoint heading as of last loop
     */
    public void process(double pinpointHeadingRad, boolean pinpointValid, boolean rebase, double fieldOffsetRad,
                        ImuInputs imu, boolean running, boolean auto, LoopContext ctx, LocSignals sig) {
        out.tripEvent = false;
        out.checked = false;
        out.wantReinit = false;
        RejectReason imuReason = RejectReason.NONE;
        boolean imuHeadingFresh = false;

        if (rebase) {
            restartHistory();
        }
        if (pinpointValid) {
            if (havePin && !rebase) {
                pinU += Angles.error(lastPinRaw, pinpointHeadingRad);
            } else if (!havePin) {
                pinU = pinpointHeadingRad;
                havePin = true;
            }
            lastPinRaw = pinpointHeadingRad;
        }

        if (!imu.connected) {
            healthy = false;
            healthyRun = 0;
        } else if (imu.fresh) {
            imuReason = health(imu, ctx);
            if (imuReason != RejectReason.NONE) {
                if (healthy || !everHealthy) {
                    windowOver = 0;
                    seedOver = 0;
                }
                healthy = false;
                healthyRun = 0;
            } else if (!healthy) {
                healthyRun++;
                if (healthyRun >= (everHealthy ? IMU_HEALTHY_SAMPLES : 1)) {
                    healthy = true;
                    everHealthy = true;
                    restartHistory(); // a new history and a new seed after a recovery
                }
            }
            if (haveImuU) {
                imuU += Angles.error(lastImuRaw, imu.yawRad);
            } else {
                imuU = imu.yawRad;
                haveImuU = true;
            }
            lastImuRaw = imu.yawRad;

            if (healthy && havePin && pinpointValid) {
                push(ctx.nowNs);
                if (seedPending || !seedValid) {
                    seedPending = false;
                    seedValid = true;
                    seedPin = pinU;
                    seedImu = imuU;
                    agreeSinceSeed = 0;
                    imuOffset = Angles.normalize(pinpointHeadingRad + fieldOffsetRad - imu.yawRad);
                }
                if (offsetPending && sameYaw == 0) {
                    offsetPending = false;
                    imuOffset = Angles.normalize(pinpointHeadingRad + fieldOffsetRad - imu.yawRad);
                }
                // A yaw bit-identical to the last sample may be the start of a freeze: it is never judged and never
                // followed, so a frozen IMU cannot trip the check before the freeze is named.
                if (running && !autoTripped && !imuMode && sameYaw == 0) {
                    check(ctx, auto, sig);
                }
                if (imuMode && sameYaw == 0) {
                    imuHeadingFresh = true;
                }
            }
        }
        if (!healthy && imu.connected && (ctx.nowNs - lastReinitNs) * 1e-9 >= IMU_REINIT_PERIOD_S && everHealthy) {
            out.wantReinit = true;
            lastReinitNs = ctx.nowNs;
        }

        out.windowOver = windowOver;
        out.seedOver = seedOver;
        out.imuMode = imuMode;
        out.autoTripped = autoTripped;
        out.seedValid = seedValid;
        out.pinpointSinceSeedRad = seedValid ? pinU - seedPin : 0.0;
        out.imuSinceSeedRad = seedValid ? imuU - seedImu : 0.0;
        sig.imuHealthy = healthy;
        sig.imuReason = imuReason;
        if (imuReason != RejectReason.NONE) {
            sig.raise(LocSignals.EVT_IMU_REFUSED);
        }
        sig.headingMode = imuMode ? PoseState.HeadingSource.IMU : PoseState.HeadingSource.PINPOINT;
        sig.imuHeadingFresh = imuHeadingFresh;
        if (imuHeadingFresh) {
            sig.imuYawRad = imu.yawRad;
        }
        sig.imuOffsetRad = imuOffset;
        sig.fastHeadingWanted = (running && auto) || imuMode;
    }

    private void check(LoopContext ctx, boolean auto, LocSignals sig) {
        out.checked = true;
        // The newest sample at or before now - window (the oldest one while the history is shorter).
        long from = ctx.nowNs - (long) (HEADING_WINDOW_S * 1e9);
        int ref = -1;
        for (int i = 0; i < ringSize; i++) {
            int k = (ringHead - 1 - i + RING) % RING;
            ref = k;
            if (ringNs[k] <= from) {
                break;
            }
        }
        double dPin = pinU - ringPin[ref];
        double dImu = imuU - ringImu[ref];
        double windowDiff = Math.abs(dPin - dImu);
        double limit = HEADING_SWITCH_RAD + HEADING_SWITCH_FRAC * Math.abs(dImu);
        out.windowLimitRad = limit;
        windowOver = windowDiff > limit ? windowOver + 1 : 0;

        double seedDiff = Math.abs((pinU - seedPin) - (imuU - seedImu));
        out.seedDiffRad = seedDiff;
        seedOver = seedDiff > HEADING_SEED_TRIP_RAD ? seedOver + 1 : 0;

        if (windowOver == 0 && seedOver == 0) {
            agreeSinceSeed++; // the offset stays: a slow Pinpoint drift agrees too
        } else {
            agreeSinceSeed = 0;
        }
        boolean windowTrip = windowOver >= WINDOW_CHECKS;
        boolean seedTrip = seedOver >= HEADING_SEED_CHECKS;
        if (!windowTrip && !seedTrip) {
            return;
        }
        out.tripEvent = true;
        out.tripBySeed = seedTrip && !windowTrip;
        sig.headingDoubtRad = Math.max(windowDiff, seedDiff);
        sig.raise(LocSignals.EVT_HEADING_DISAGREE);
        if (auto) {
            autoTripped = true;
            sig.tripReason = RejectReason.HEADING_DISAGREE;
            sig.latchHold(RejectReason.HEADING_DISAGREE);
        } else {
            imuMode = true;
            sig.raise(LocSignals.EVT_HEADING_SOURCE_IMU);
        }
    }

    private RejectReason health(ImuInputs imu, LoopContext ctx) {
        double yaw = imu.yawRad;
        RejectReason bad = RejectReason.NONE;
        if (imu.quatW == 1.0 && imu.quatX == 0.0 && imu.quatY == 0.0 && imu.quatZ == 0.0) {
            bad = RejectReason.IMU_IDENTITY;
        } else if (haveLast && yaw == 0.0 && lastYaw != 0.0) {
            bad = RejectReason.IMU_ZERO;
        } else if (haveLast) {
            double dt = Math.max(0.0, (imu.sampleNs - lastYawNs) * 1e-9);
            double maxTurn = Math.toRadians(ODOM_MAX_TURN_DPS);
            if (Math.abs(Angles.error(lastYaw, yaw)) > maxTurn * dt + JUMP_SLACK_RAD) {
                bad = RejectReason.IMU_JUMP;
            }
        }
        if (haveLast && Double.doubleToRawLongBits(yaw) == Double.doubleToRawLongBits(lastYaw)) {
            sameYaw++;
            if (bad == RejectReason.NONE && sameYaw >= IMU_FROZEN_SAMPLES - 1
                    && Math.abs(pinU - pinAtYawChange) > IMU_FROZEN_TURN_RAD) {
                bad = RejectReason.IMU_FROZEN;
            }
        } else {
            sameYaw = 0;
            pinAtYawChange = pinU;
        }
        haveLast = true;
        lastYaw = yaw;
        lastYawNs = imu.sampleNs;
        return bad;
    }

    private void push(long ns) {
        ringNs[ringHead] = ns;
        ringPin[ringHead] = pinU;
        ringImu[ringHead] = imuU;
        ringHead = (ringHead + 1) % RING;
        if (ringSize < RING) {
            ringSize++;
        }
    }
}
