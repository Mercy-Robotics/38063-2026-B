package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The Pinpoint heading against the hub IMU (LOCALIZATION.md 6.4 and 6.6.6; AUTO-SPIN.md 4.1 patch 04, cause C1). This is
 * patch 04's rule with the IMU health rules, <b>not</b> FieldLab's one-loop rule (M3 G22): a trip needs agreeing checks in
 * a row, and an unhealthy IMU never trips and is never followed. It runs on each fresh IMU sample while the OpMode runs.
 * <ul>
 *   <li><b>Window check</b> (fast faults): the heading change over the last {@code Loc.HEADING_WINDOW_S} from both sources;
 *       more than {@code HEADING_SWITCH_DEG + HEADING_SWITCH_FRAC x |IMU turn|} ({@link #windowLimitRad}) on
 *       {@link #WINDOW_CHECKS} checks in a row trips.</li>
 *   <li><b>Seed check</b> (slow drift): the change since the seed ({@link #setSeed}: the INIT zero, a re-seed, the START
 *       assert) from both sources; more than {@code HEADING_SEED_TRIP_DEG} on {@code HEADING_SEED_CHECKS} checks in a row
 *       trips. A bad zero of 2 deg/s stays under the window limit forever but not under this one.</li>
 *   <li><b>IMU health</b>: a sample is refused, and the check is off until {@code Loc.IMU_HEALTHY_SAMPLES} (10) healthy
 *       samples in a row (then a new seed), when the yaw is bit-identical for {@code Loc.IMU_FROZEN_SAMPLES} (10) samples
 *       while the Pinpoint turned more than {@code Loc.IMU_FROZEN_TURN_DEG} (5) ({@link RejectReason#IMU_FROZEN}); the quaternion is the identity
 *       ({@link RejectReason#IMU_IDENTITY}); the yaw is exactly 0 after being elsewhere ({@link RejectReason#IMU_ZERO}); or
 *       it moved more than {@code Loc.ODOM_MAX_TURN_DPS} allows since the last sample ({@link RejectReason#IMU_JUMP}).
 *       A sample whose yaw is bit-identical to the last one is never checked (it may be the start of a freeze).
 *       While unhealthy, a re-initialize is asked at most once every {@code Loc.IMU_REINIT_PERIOD_S} (6.6.7).</li>
 *   <li><b>A trip in AUTO</b>: {@link RejectReason#HEADING_DISAGREE} and the hold, on the same loop, for the rest of AUTO
 *       (README R-SPIN-1, HOLD). {@code Loc.AUTO_HEADING_DISAGREE_ACTION} = IMU (continue on the IMU heading) needs a
 *       healthy IMU and a tag lock first, which only {@code QbLocalizer} knows; it is not built, so a trip always holds.</li>
 *   <li><b>A trip in TeleOp</b>: IMU heading mode for the rest of the OpMode (no switching back): every fresh healthy
 *       sample is a heading measurement {@code z = imuYawRad + imuOffsetRad} in {@code LocSignals}, where the offset
 *       ({@code c_imu}, IMU yaw to field heading) was saved at the last agreeing check.</li>
 *   <li><b>Fast heading</b>: {@code LocSignals.fastHeadingWanted} (the IMU slot every 5th loop) while AUTO runs and in IMU
 *       mode.</li>
 *   <li><b>A Pinpoint reset is not a turn</b> (6.2, 6.6.7): while a reset is expected or on the loop it is confirmed
 *       ({@code rebase}), the Pinpoint heading is re-based without adding the step, the history is cleared, and the seed is
 *       re-taken; {@link #restartHistory} does the same after a {@code PINPOINT_BACK} re-seed.</li>
 * </ul>
 * Pure Java, SI, no allocation after construction.
 */
public final class HeadingCheck {
    /** Window checks in a row that trip (6.4: two). */
    public static final int WINDOW_CHECKS = 2;
    /** Slack on the jump rule for the IMU's own noise and stamp jitter (rad) [est]. */
    public static final double JUMP_SLACK_RAD = Math.toRadians(2.0);
    /** History ring (fresh samples; a burst gives one per loop, so 2 s at 100 Hz fits). */
    static final int RING = 256;

    /** One loop's result, filled in place. */
    public static final class Out {
        /** The IMU passed the health rules on its last sample (false with no IMU). */
        public boolean imuHealthy;
        /** The health refusal of this loop's sample (NONE when healthy or no sample). */
        public RejectReason imuReason = RejectReason.NONE;
        /** A check ran this loop. */
        public boolean checked;
        /** The last window difference and its limit (rad). */
        public double windowDiffRad;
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
        /** IMU heading mode (TeleOp, after a trip; no switching back). */
        public boolean imuMode;
        /** AUTO tripped: HEADING_DISAGREE and the hold. Latched for the OpMode. */
        public boolean autoTripped;
        /** Ask the IMU to re-initialize (to {@code ImuOutputs.requestReinit}). */
        public boolean wantReinit;
        /** {@code c_imu}: the IMU-to-field heading offset from the last agreeing check (rad). */
        public double imuOffsetRad;
        /** The seed exists, and the heading changes since it from the Pinpoint and the IMU (rad; HeadingGate). */
        public boolean seedValid;
        public double pinpointSinceSeedRad;
        public double imuSinceSeedRad;
        /** Checks in a row since the seed with both rules inside their limits (the 6.6.7 SUSPECT confirmation). */
        public int agreeSinceSeed;
    }

    private final Out out = new Out();
    private final TuningView view;
    private final int slotSwitch;
    private final int slotFrac;
    private final int slotWindowS;
    private final int slotSeedTrip;
    private final int slotSeedChecks;
    private final int slotMaxTurn;
    private final int slotFrozenSamples;
    private final int slotFrozenTurn;
    private final int slotHealthySamples;
    private final int slotReinitS;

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

    /** A check over this tuning view (slots looked up once here). */
    public HeadingCheck(TuningView view) {
        this.view = view;
        slotSwitch = OdometryGuard.slot(view, "Loc.HEADING_SWITCH_DEG");
        slotFrac = OdometryGuard.slot(view, "Loc.HEADING_SWITCH_FRAC");
        slotWindowS = OdometryGuard.slot(view, "Loc.HEADING_WINDOW_S");
        slotSeedTrip = OdometryGuard.slot(view, "Loc.HEADING_SEED_TRIP_DEG");
        slotSeedChecks = OdometryGuard.slot(view, "Loc.HEADING_SEED_CHECKS");
        slotMaxTurn = OdometryGuard.slot(view, "Loc.ODOM_MAX_TURN_DPS");
        slotFrozenSamples = OdometryGuard.slot(view, "Loc.IMU_FROZEN_SAMPLES");
        slotFrozenTurn = OdometryGuard.slot(view, "Loc.IMU_FROZEN_TURN_DEG");
        slotHealthySamples = OdometryGuard.slot(view, "Loc.IMU_HEALTHY_SAMPLES");
        slotReinitS = OdometryGuard.slot(view, "Loc.IMU_REINIT_PERIOD_S");
    }

    /** This check's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /** A new OpMode: IMU mode, the trip, the history, and the seed all clear. */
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
    }

    /** Re-seeds the seed check from the next healthy sample (INIT zero, re-seed, START assert). */
    public void setSeed() {
        seedPending = true;
    }

    /**
     * A re-seed of the pose (6.2 {@code PINPOINT_BACK}): the window history is cleared, the counts start again, and the
     * seed is re-taken from the next healthy sample, so the turn the IMU saw while the Pinpoint was down is not read as a
     * disagreement.
     */
    public void restartHistory() {
        ringSize = 0;
        seedPending = true;
        windowOver = 0;
        seedOver = 0;
    }

    /** The window limit for an IMU turn of {@code imuTurnRad}: {@code HEADING_SWITCH_DEG + HEADING_SWITCH_FRAC x |turn|}. */
    public double windowLimitRad(double imuTurnRad) {
        return Math.toRadians(view.getDouble(slotSwitch)) + view.getDouble(slotFrac) * Math.abs(imuTurnRad);
    }

    /**
     * A healthy IMU confirms the Pinpoint heading (6.6.7, SUSPECT): {@code HEADING_SEED_CHECKS} checks in a row since the
     * last seed, with both rules inside their limits.
     */
    public boolean confirmsHeading() {
        return healthy && seedValid && agreeSinceSeed >= Math.max(1, OdometryGuard.count(view, slotSeedChecks));
    }

    /** IMU heading mode (TeleOp, after a trip). */
    public boolean imuMode() {
        return imuMode;
    }

    /** The IMU passed the health rules on its last sample. */
    public boolean imuHealthy() {
        return healthy;
    }

    /**
     * One loop.
     *
     * @param pinpointHeadingRad the Pinpoint heading {@code OdometryGuard} passed or held (Pinpoint frame)
     * @param pinpointValid      that heading is from an accepted reading this loop
     * @param fieldOffsetRad     the field heading minus the Pinpoint heading as of last loop ({@code T}'s rotation), so
     *                           {@code c_imu} maps IMU yaw to the field heading
     * @param imu                this loop's logged hub IMU inputs
     * @param running            the OpMode is running (after START)
     * @param auto               the running OpMode is AUTO (a trip holds); false is TeleOp (a trip switches to IMU mode)
     * @param ctx                this loop's time
     * @param sig                the guards' signals (may be null in a bare test)
     */
    public void process(double pinpointHeadingRad, boolean pinpointValid, double fieldOffsetRad, ImuInputs imu,
                        boolean running, boolean auto, LoopContext ctx, LocSignals sig) {
        process(pinpointHeadingRad, pinpointValid, false, fieldOffsetRad, imu, running, auto, ctx, sig);
    }

    /**
     * One loop, with the reset flag.
     *
     * @param rebase a Pinpoint reset is expected or was confirmed this loop ({@code OdometryGuard}): the heading step it
     *               brings is not a turn, so the Pinpoint heading is re-based, the history cleared, and the seed re-taken
     */
    public void process(double pinpointHeadingRad, boolean pinpointValid, boolean rebase, double fieldOffsetRad,
                        ImuInputs imu, boolean running, boolean auto, LoopContext ctx, LocSignals sig) {
        out.tripEvent = false;
        out.checked = false;
        out.wantReinit = false;
        out.imuReason = RejectReason.NONE;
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

        boolean connected = imu != null && imu.connected;
        if (!connected) {
            healthy = false;
            healthyRun = 0;
        } else if (imu.fresh) {
            RejectReason bad = health(imu, ctx);
            out.imuReason = bad;
            if (bad != RejectReason.NONE) {
                if (healthy || !everHealthy) {
                    windowOver = 0;
                    seedOver = 0;
                }
                healthy = false;
                healthyRun = 0;
            } else if (!healthy) {
                healthyRun++;
                if (healthyRun >= (everHealthy ? Math.max(1, OdometryGuard.count(view, slotHealthySamples)) : 1)) {
                    healthy = true;
                    everHealthy = true;
                    ringSize = 0; // a new history and a new seed after a recovery
                    seedPending = true;
                    windowOver = 0;
                    seedOver = 0;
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
                // A yaw bit-identical to the last sample may be the start of a freeze (IMU_FROZEN needs 10): it is
                // never judged, so a frozen IMU cannot trip the check before the freeze is named (6.4).
                if (running && !autoTripped && !imuMode && sameYaw == 0) {
                    check(ctx, auto, pinpointHeadingRad, fieldOffsetRad, imu.yawRad, sig);
                }
                if (imuMode && sameYaw == 0) {
                    imuHeadingFresh = true; // a repeated yaw is never followed (it may be a freeze not yet named)
                }
            }
        }
        if (!healthy && connected && (ctx.nowNs - lastReinitNs) * 1e-9 >= view.getDouble(slotReinitS) && everHealthy) {
            out.wantReinit = true;
            lastReinitNs = ctx.nowNs;
        }

        out.imuHealthy = healthy;
        out.windowOver = windowOver;
        out.seedOver = seedOver;
        out.imuMode = imuMode;
        out.autoTripped = autoTripped;
        out.imuOffsetRad = imuOffset;
        out.seedValid = seedValid;
        out.agreeSinceSeed = seedValid ? agreeSinceSeed : 0;
        out.pinpointSinceSeedRad = seedValid ? pinU - seedPin : 0.0;
        out.imuSinceSeedRad = seedValid ? imuU - seedImu : 0.0;
        if (sig != null) {
            sig.imuHealthy = healthy;
            sig.imuReason = out.imuReason;
            if (out.imuReason != RejectReason.NONE) {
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
    }

    private void check(LoopContext ctx, boolean auto, double pinRaw, double fieldOffsetRad, double imuRaw,
                       LocSignals sig) {
        out.checked = true;
        // Window check: the newest sample at or before now - window (the oldest one while the history is shorter).
        long from = ctx.nowNs - (long) (view.getDouble(slotWindowS) * 1e9);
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
        double limit = windowLimitRad(dImu);
        out.windowDiffRad = windowDiff;
        out.windowLimitRad = limit;
        windowOver = windowDiff > limit ? windowOver + 1 : 0;

        double seedDiff = Math.abs((pinU - seedPin) - (imuU - seedImu));
        out.seedDiffRad = seedDiff;
        seedOver = seedDiff > Math.toRadians(view.getDouble(slotSeedTrip)) ? seedOver + 1 : 0;

        if (windowOver == 0 && seedOver == 0) {
            imuOffset = Angles.normalize(pinRaw + fieldOffsetRad - imuRaw); // c_imu at the last agreeing check
            agreeSinceSeed++;
        } else {
            agreeSinceSeed = 0;
        }
        boolean windowTrip = windowOver >= WINDOW_CHECKS;
        boolean seedTrip = seedOver >= Math.max(1, OdometryGuard.count(view, slotSeedChecks));
        if (!windowTrip && !seedTrip) {
            return;
        }
        out.tripEvent = true;
        out.tripBySeed = seedTrip && !windowTrip;
        if (sig != null) {
            sig.raise(LocSignals.EVT_HEADING_DISAGREE);
        }
        if (auto) {
            autoTripped = true;
            if (sig != null) {
                sig.tripReason = RejectReason.HEADING_DISAGREE;
                sig.latchHold(RejectReason.HEADING_DISAGREE);
            }
        } else {
            imuMode = true;
            if (sig != null) {
                sig.raise(LocSignals.EVT_HEADING_SOURCE_IMU);
            }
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
            double maxTurn = Math.toRadians(view.getDouble(slotMaxTurn));
            if (Math.abs(Angles.error(lastYaw, yaw)) > maxTurn * dt + JUMP_SLACK_RAD) {
                bad = RejectReason.IMU_JUMP;
            }
        }
        if (haveLast && Double.doubleToRawLongBits(yaw) == Double.doubleToRawLongBits(lastYaw)) {
            sameYaw++;
            if (bad == RejectReason.NONE && sameYaw >= OdometryGuard.count(view, slotFrozenSamples) - 1
                    && Math.abs(pinU - pinAtYawChange) > Math.toRadians(view.getDouble(slotFrozenTurn))) {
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
