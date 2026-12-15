package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The Pinpoint gyro zero, taken only when the robot is still (LOCALIZATION.md 6.6.1; AUTO-SPIN.md 4.1 patch 01 plus the hub
 * IMU as a second stillness witness, cause C1). The zero bakes the turn rate of its moment into the gyro bias, so a zero
 * taken while the robot moved drifts for the whole match while the device still says READY.
 * <ul>
 *   <li><b>Armed by the INIT confirm</b> ({@link #initConfirm}, the right stick 1 s hold). Nothing is zeroed before it.</li>
 *   <li><b>Still</b> = both pods moved at most {@code Loc.GYRO_STILL_TICKS} over {@code Loc.GYRO_STILL_S} <b>and</b> the hub
 *       IMU turned slower than {@code Loc.GYRO_STILL_IMU_DPS} over the same window (rate and yaw change). A carried robot has
 *       still pods but a turning IMU: not still. With no healthy IMU the pods alone decide (pods-only mode, said on the INIT
 *       line and as {@link GyroState#NO_IMU_PODS_ONLY}).</li>
 *   <li><b>The zero</b>: the first is {@code requestResetPosAndImu} (the one position write, PORT-MAP.md F2); every later one
 *       is {@code requestRecalibrateImu} (gyro only). Each request is a one-loop pulse (the IO acts on its rising edge). The
 *       zero has landed when the status is READY again at least {@link #ZERO_MIN_S} after the request and the IO counted
 *       the write ({@code resetCount}) or the status went through CALIBRATING or NOT_READY; after
 *       {@link #ZERO_TIMEOUT_S} it counts as landed (the drift check is the real proof).</li>
 *   <li><b>Drift check</b> on the next still window after each zero: the Pinpoint heading change under
 *       {@code Loc.GYRO_DRIFT_MAX_DPS}, and with a healthy IMU within that rate of the IMU's own change. A failed check
 *       re-zeros at once (the robot is still); {@code Loc.GYRO_MAX_ZEROS} failures in a row give
 *       {@link GyroState#REFUSED} until a new INIT confirm. The check keeps running on every later still window in INIT.</li>
 *   <li><b>Movement, then stillness</b> re-zeros ({@code recalibrateIMU}); the state stays as it was while the robot moves,
 *       because the old zero was taken still. {@code QbLocalizer} absorbs any heading step into {@code T} (through
 *       {@link OdometryGuard}'s confirmed reset), so the fused pose does not move.</li>
 *   <li><b>Moved after the seed</b>: pods moved more than {@code Loc.SEED_MOVED_M} (3 in) or the heading turned more than
 *       {@code Loc.SEED_MOVED_DEG} (5 deg) since the first zero: {@link Out#movedAfterSeed} (PLACED fails until a new
 *       confirm).</li>
 *   <li><b>Only in INIT.</b> After {@link #start()} nothing is zeroed, except the 6.6.7 recovery: while the heading is
 *       SUSPECT ({@code LocSignals.headingSuspect}), the robot commanded still for {@code Loc.GYRO_RECOVERY_STILL_S} and still by
 *       the rules above gets one {@code recalibrateIMU}; when it lands, SUSPECT clears.</li>
 *   <li>{@code Loc.DISABLE_GYRO_GUARD} (test builds only: ignored while {@code MatchLock.MATCH_LOCK} is on) takes the
 *       old, unguarded zero at the INIT confirm, moving or not, with no drift check (AutoSpinSimTest R4).</li>
 * </ul>
 * {@link #statusLine} gives the INIT line for every {@link GyroState}. Pure Java, SI, no allocation after construction.
 */
public final class GyroGuard {
    /** A zero is not judged as landed before this (s; the Pinpoint calibrates about 0.25 s, AUTO-SPIN.md 8.1). */
    public static final double ZERO_MIN_S = 0.3;
    /** A zero with no landing evidence counts as landed after this (s) [est]. */
    public static final double ZERO_TIMEOUT_S = 2.0;
    /** A reset the guard sees within this after its own zero landed is that zero, not a restart (s) [est]. */
    public static final double ZERO_GRACE_S = 1.0;
    /** Inches to meters (the StarterBot's {@code START_POSE_TOL_IN} is in inches). */
    static final double M_PER_INCH = QbLocalizer.INCH_M;

    /** One loop's result, filled in place. */
    public static final class Out {
        public GyroState state = GyroState.WAITING_STILL;
        /** The INIT confirm armed the guard. */
        public boolean armed;
        /** A zero request is out and has not landed (START waits for it, 6.6.4). */
        public boolean zeroing;
        /** This loop: a zero was requested ({@code GYRO_ZERO_START}). */
        public boolean zeroStartEvent;
        /** This loop: a zero landed ({@code GYRO_ZERO_DONE}); {@link #fullReset} tells which kind. */
        public boolean zeroDoneEvent;
        /** The zero that landed this loop was the full {@code resetPosAndIMU} (seed {@code T} from the start spot). */
        public boolean fullReset;
        /** This loop: a drift check failed ({@code GYRO_DRIFT}). */
        public boolean driftEvent;
        /** This loop: the guard refused ({@code GYRO_REFUSED}). */
        public boolean refusedEvent;
        /** This loop: the robot moved after the seed ({@code ROBOT_MOVED_AFTER_SEED}). */
        public boolean movedEvent;
        /** Latched until the next INIT confirm: PLACED fails. */
        public boolean movedAfterSeed;
        /** The last measured drift (rad/s, the Pinpoint's heading change over a still window). */
        public double driftRadPerS;
        /** Failed drift checks in a row (the "zero N of 3" count). */
        public int driftStreak;
        /** Zeros requested this OpMode (full and recalibrate). */
        public int zeros;
        /** Pod motion over the current window (ticks/s, the larger pod) and the IMU rate (rad/s), for the line. */
        public double podTicksPerS;
        public double imuRateRadPerS;
        /** The hub IMU took part in the stillness and drift rules. */
        public boolean imuUsed;
        /** The pod ticks and IMU rate over the last still window (the GYRO_ZERO_DONE values). */
        public int stillPodTicks;
        public double stillImuRateRadPerS;
        /** The guard is forced off ({@code DISABLE_GYRO_GUARD} in a test build). */
        public boolean disabled;
    }

    private final Out out = new Out();
    private final TuningView view;
    private final int slotStillTicks;
    private final int slotStillImu;
    private final int slotStillS;
    private final int slotDriftMax;
    private final int slotMaxZeros;
    private final int slotDisable;
    private final int slotMovedPos;
    private final int slotMovedHeading;
    private final int slotRecoveryS;

    private boolean armed;
    private boolean started;
    private GyroState state = GyroState.WAITING_STILL;
    private boolean everZeroed;
    private boolean fullResetSent;
    private int driftStreak;
    private int zeros;
    private double driftRadPerS;
    private boolean refused;

    private boolean zeroInFlight;
    private boolean zeroIsFull;
    private boolean zeroIsRecovery;
    private long zeroRequestNs;
    private int zeroResetCount;
    private boolean zeroSawNotReady;
    private boolean pulseFull;
    private boolean pulseRecalibrate;
    private long zeroLandedNs = Long.MIN_VALUE / 2;
    /** The robot moved since the last zero: the next still window re-zeros. */
    private boolean rezeroPending;

    private boolean winValid;
    private boolean winRestart;
    private long winStartNs;
    private int winX0;
    private int winY0;
    private double winHeading0;
    private boolean winImu;
    private double winImuYaw0;
    private boolean winImuYawSet;
    private double winImuMaxRate;
    private double lastImuYaw;

    private boolean seedValid;
    private double seedX;
    private double seedY;
    private double seedTurn;
    private double lastHeading;
    private boolean lastHeadingValid;
    private boolean movedAfterSeed;

    private double stillCommandedS;
    private boolean pinpointRestart;

    /** A guard over this tuning view (slots looked up once here). */
    public GyroGuard(TuningView view) {
        this.view = view;
        slotStillTicks = OdometryGuard.slot(view, "Loc.GYRO_STILL_TICKS");
        slotStillImu = OdometryGuard.slot(view, "Loc.GYRO_STILL_IMU_DPS");
        slotStillS = OdometryGuard.slot(view, "Loc.GYRO_STILL_S");
        slotDriftMax = OdometryGuard.slot(view, "Loc.GYRO_DRIFT_MAX_DPS");
        slotMaxZeros = OdometryGuard.slot(view, "Loc.GYRO_MAX_ZEROS");
        slotDisable = OdometryGuard.slot(view, "Loc.DISABLE_GYRO_GUARD");
        slotMovedPos = OdometryGuard.slot(view, "Loc.SEED_MOVED_M");
        slotMovedHeading = OdometryGuard.slot(view, "Loc.SEED_MOVED_DEG");
        slotRecoveryS = OdometryGuard.slot(view, "Loc.GYRO_RECOVERY_STILL_S");
    }

    private boolean stillNow;

    /** This guard's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /**
     * The INIT confirm (right stick 1 s hold): arms the first zero, and starts over after REFUSED or a move after the seed.
     * Ignored after START.
     */
    public void initConfirm() {
        if (started) {
            return;
        }
        armed = true;
        refused = false;
        driftStreak = 0;
        movedAfterSeed = false;
        seedValid = false;
        winValid = false;
        rezeroPending = everZeroed; // a new confirm takes a new zero (recalibrate) once still
        if (!zeroInFlight) {
            state = GyroState.WAITING_STILL;
        }
    }

    /** START: from here on nothing is zeroed except the 6.6.7 recovery. */
    public void start() {
        started = true;
    }

    /** A new OpMode: everything back to unarmed. */
    public void reset() {
        armed = false;
        started = false;
        state = GyroState.WAITING_STILL;
        everZeroed = false;
        fullResetSent = false;
        driftStreak = 0;
        zeros = 0;
        driftRadPerS = 0.0;
        refused = false;
        zeroInFlight = false;
        zeroLandedNs = Long.MIN_VALUE / 2;
        rezeroPending = false;
        winValid = false;
        seedValid = false;
        lastHeadingValid = false;
        movedAfterSeed = false;
        stillCommandedS = 0.0;
        pinpointRestart = false;
    }

    /**
     * {@code PinpointSetup} saw a restart (two wrong read-backs): in INIT, re-zero once still; after START the heading
     * becomes SUSPECT on the next {@link #process} (6.6.7).
     */
    public void pinpointRestarted() {
        pinpointRestart = true;
    }

    /** True while a zero request is out (a NOT_READY or CALIBRATING the guard explains; START waits). */
    public boolean zeroInProgress() {
        return zeroInFlight;
    }

    /** This loop's still window is complete (the pods and the IMU still for the window; the zero's own stillness test). */
    public boolean stillNow() {
        return stillNow;
    }

    /** The current state. */
    public GyroState state() {
        return state;
    }

    /**
     * One loop. Reads the Pinpoint and IMU inputs, steps the still window, the zero, and the drift check, sets this loop's
     * zero pulse on {@code req} (only {@code requestResetPosAndImu} and {@code requestRecalibrateImu}), and writes
     * {@code sig.gyroState}, {@code sig.headingSuspect} (6.6.7), and the gyro events.
     *
     * @param odo                 this loop's logged Pinpoint inputs (pod ticks, heading, status, resetCount)
     * @param imu                 this loop's logged hub IMU inputs
     * @param imuHealthy          the hub IMU passes the 6.4 health rules ({@code HeadingCheck}; false with no IMU)
     * @param driveCommandedStill every drive power this loop is exactly 0 (the 6.6.7 recovery after START)
     * @param ctx                 this loop's time
     * @param req                 the Pinpoint request outputs
     * @param sig                 the guards' signals for this loop
     */
    public void process(OdometryInputs odo, ImuInputs imu, boolean imuHealthy, boolean driveCommandedStill,
                        LoopContext ctx, OdometryOutputs req, LocSignals sig) {
        clearEvents();
        pulseFull = false;
        pulseRecalibrate = false;
        boolean imuOk = imu != null && imu.connected && imuHealthy;
        out.imuUsed = imuOk;
        out.disabled = disabledNow();

        boolean ownZero = zeroInFlight || (ctx.nowNs - zeroLandedNs) * 1e-9 < ZERO_GRACE_S;
        boolean foreignReset = pinpointRestart || (sig != null && sig.resetSeen && !ownZero);
        if (sig != null && started && foreignReset && !sig.headingSuspect) {
            sig.headingSuspect = true; // 6.6.7: a power-up zero may have been taken while the robot moved
            sig.raise(LocSignals.EVT_HEADING_SUSPECT);
        }
        if (!started && foreignReset && armed && !refused && everZeroed) {
            rezeroPending = true; // 6.6.7 INIT row: settings written again, re-zero once still
        }
        pinpointRestart = false;

        if (zeroInFlight) {
            landing(odo, ctx, sig);
        }
        trackSeed(odo);
        boolean stillWindowDone = window(odo, imu, imuOk, ctx);
        stillNow = stillWindowDone;
        stillCommandedS = driveCommandedStill ? stillCommandedS + ctx.dtS : 0.0;

        if (out.disabled) {
            if (armed && !everZeroed && !zeroInFlight && !started) {
                request(true, false, ctx, odo);
            }
        } else if (!started) {
            if (armed && !refused && !zeroInFlight && stillWindowDone) {
                onStillWindow(odo, imuOk, ctx);
            }
        } else if (sig != null && sig.headingSuspect && !zeroInFlight && stillWindowDone
                && stillCommandedS + 1e-9 >= view.getDouble(slotRecoveryS)) {
            request(false, true, ctx, odo); // the one allowed post-START zero (6.6.7)
        }

        req.requestResetPosAndImu = pulseFull;
        req.requestRecalibrateImu = pulseRecalibrate;
        state = refused ? GyroState.REFUSED : state;
        publish(sig);
    }

    /**
     * The INIT line, one of: {@code Gyro: waiting for INIT confirm}, {@code Gyro: waiting for still (pods 31 ticks/s, IMU
     * 4.2 deg/s)}, {@code Gyro: zeroing}, {@code Gyro: OK, drift 0.02 deg/s}, {@code Gyro: DRIFTING 0.9 deg/s, zero 2 of 3},
     * {@code Gyro: DRIFTING 0.9 deg/s, REFUSED: hands off, then hold RS 1 s}, {@code Gyro: no IMU, pods only, drift 0.02
     * deg/s}; with no IMU the waiting line ends {@code no IMU} instead of the IMU rate. No allocation.
     */
    public void statusLine(StringBuilder sb) {
        sb.append("Gyro: ");
        if (out.disabled) {
            sb.append("GUARD OFF (test build), ");
        }
        if (!armed && !everZeroed) {
            sb.append("waiting for INIT confirm (hands off, hold RS 1 s)");
            return;
        }
        switch (state) {
            case WAITING_STILL:
                sb.append("waiting for still (pods ");
                appendFixed(sb, out.podTicksPerS, 0);
                sb.append(" ticks/s, ");
                if (out.imuUsed) {
                    sb.append("IMU ");
                    appendFixed(sb, Math.toDegrees(out.imuRateRadPerS), 1);
                    sb.append(" deg/s)");
                } else {
                    sb.append("no IMU)");
                }
                break;
            case ZEROING:
                sb.append("zeroing");
                break;
            case OK:
                sb.append("OK, drift ");
                appendFixed(sb, Math.toDegrees(driftRadPerS), 2);
                sb.append(" deg/s");
                break;
            case DRIFTING:
                sb.append("DRIFTING ");
                appendFixed(sb, Math.toDegrees(driftRadPerS), 1);
                sb.append(" deg/s, zero ").append(driftStreak + 1).append(" of ")
                        .append(OdometryGuard.count(view, slotMaxZeros));
                break;
            case REFUSED:
                sb.append("DRIFTING ");
                appendFixed(sb, Math.toDegrees(driftRadPerS), 1);
                sb.append(" deg/s, REFUSED: hands off, then hold RS 1 s");
                break;
            case NO_IMU_PODS_ONLY:
                sb.append("no IMU, pods only, drift ");
                appendFixed(sb, Math.toDegrees(driftRadPerS), 2);
                sb.append(" deg/s");
                break;
            default:
                sb.append(state.label);
                break;
        }
    }

    /** The "moved after the INIT confirm" line, or nothing when the robot stayed placed. */
    public void movedLine(StringBuilder sb) {
        if (movedAfterSeed) {
            sb.append("Robot moved after INIT confirm: re-place, hands off, hold RS 1 s");
        }
    }

    /** Appends {@code v} with {@code decimals} digits after the point (0 to 3), rounded, without allocating. */
    public static void appendFixed(StringBuilder sb, double v, int decimals) {
        if (Double.isNaN(v) || Double.isInfinite(v)) {
            sb.append('?');
            return;
        }
        long scale = 1;
        for (int i = 0; i < decimals; i++) {
            scale *= 10;
        }
        long n = Math.round(Math.abs(v) * scale);
        if (v < 0 && n != 0) {
            sb.append('-');
        }
        sb.append(n / scale);
        if (decimals > 0) {
            sb.append('.');
            long frac = n % scale;
            for (long p = scale / 10; p > 0; p /= 10) {
                sb.append((char) ('0' + (frac / p) % 10));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ internals

    private boolean disabledNow() {
        return !MatchLock.MATCH_LOCK && OdometryGuard.count(view, slotDisable) != 0;
    }

    private void clearEvents() {
        out.zeroStartEvent = false;
        out.zeroDoneEvent = false;
        out.fullReset = false;
        out.driftEvent = false;
        out.refusedEvent = false;
        out.movedEvent = false;
    }

    /** A complete still window in INIT, armed, no zero in flight. */
    private void onStillWindow(OdometryInputs odo, boolean imuOk, LoopContext ctx) {
        out.stillPodTicks = Math.max(Math.abs(odo.xPodTicks - winX0), Math.abs(odo.yPodTicks - winY0));
        if (!everZeroed) {
            request(true, false, ctx, odo);
            return;
        }
        if (rezeroPending) {
            rezeroPending = false;
            request(false, false, ctx, odo);
            return;
        }
        // The drift check (after each zero, and on every later still window in INIT).
        double windowS = view.getDouble(slotStillS);
        double dPinpoint = Angles.error(winHeading0, odo.headingRad);
        double rate = Math.abs(dPinpoint) / windowS;
        double limit = Math.toRadians(view.getDouble(slotDriftMax));
        boolean pass = rate < limit;
        if (pass && imuOk && winImuYawSet) {
            double dImu = Angles.error(winImuYaw0, lastImuYaw);
            pass = Math.abs(dPinpoint - dImu) / windowS < limit;
        }
        driftRadPerS = rate;
        if (pass) {
            driftStreak = 0;
            state = imuOk ? GyroState.OK : GyroState.NO_IMU_PODS_ONLY;
            return;
        }
        out.driftEvent = true;
        driftStreak++;
        if (driftStreak >= OdometryGuard.count(view, slotMaxZeros)) {
            refused = true;
            state = GyroState.REFUSED;
            out.refusedEvent = true;
            return;
        }
        state = GyroState.DRIFTING;
        request(false, false, ctx, odo); // re-zero at once: the robot is still
    }

    /** Steps the still window; returns true when a full still window completed on this loop (the window restarts). */
    private boolean window(OdometryInputs odo, ImuInputs imu, boolean imuOk, LoopContext ctx) {
        boolean ready = odo.status == OdometryInputs.Status.READY;
        if (imuOk && imu.fresh) {
            lastImuYaw = imu.yawRad;
        }
        if (odo.status == OdometryInputs.Status.FAULT_BAD_READ && !zeroInFlight) {
            return false; // a failed CRC read holds the last pose: skip the sample, keep the window (R8 scattered reads)
        }
        if (!ready || zeroInFlight) {
            winValid = false;
            out.podTicksPerS = 0.0;
            return false;
        }
        if (!winValid || winRestart || winImu != imuOk) {
            winRestart = false;
            openWindow(odo, imu, imuOk, ctx);
            return false;
        }
        double elapsed = (ctx.nowNs - winStartNs) * 1e-9;
        int ticks = OdometryGuard.count(view, slotStillTicks);
        int podMove = Math.max(Math.abs(odo.xPodTicks - winX0), Math.abs(odo.yPodTicks - winY0));
        out.podTicksPerS = elapsed > 0 ? podMove / Math.max(elapsed, 1e-3) : 0.0;
        boolean moving = podMove > ticks;
        if (imuOk) {
            double stillRate = Math.toRadians(view.getDouble(slotStillImu));
            if (imu.fresh) {
                double r = Math.abs(imu.yawRateRadPerS);
                if (r > winImuMaxRate) {
                    winImuMaxRate = r;
                }
                if (!winImuYawSet) {
                    winImuYaw0 = imu.yawRad;
                    winImuYawSet = true;
                }
            }
            out.imuRateRadPerS = winImuMaxRate;
            if (winImuMaxRate >= stillRate) {
                moving = true;
            } else if (elapsed + 1e-9 >= view.getDouble(slotStillS) && winImuYawSet
                    && Math.abs(Angles.error(winImuYaw0, lastImuYaw)) > stillRate * elapsed) {
                moving = true; // a slow carried turn the rate samples missed: the yaw moved over the window
            }
        } else {
            out.imuRateRadPerS = 0.0;
        }
        if (moving) {
            if (everZeroed && !started) {
                rezeroPending = true;
            }
            openWindow(odo, imu, imuOk, ctx);
            return false;
        }
        if (elapsed + 1e-9 >= view.getDouble(slotStillS)) {
            out.stillImuRateRadPerS = winImuMaxRate;
            winRestart = true; // the caller judges this window now; the next one opens on the next loop
            return true;
        }
        return false;
    }

    private void openWindow(OdometryInputs odo, ImuInputs imu, boolean imuOk, LoopContext ctx) {
        winValid = true;
        winStartNs = ctx.nowNs;
        winX0 = odo.xPodTicks;
        winY0 = odo.yPodTicks;
        winHeading0 = odo.headingRad;
        winImu = imuOk;
        winImuMaxRate = 0.0;
        winImuYawSet = false;
        if (imuOk && imu.fresh) {
            winImuYaw0 = imu.yawRad;
            winImuYawSet = true;
            winImuMaxRate = Math.abs(imu.yawRateRadPerS);
        }
    }

    private void request(boolean full, boolean recovery, LoopContext ctx, OdometryInputs odo) {
        boolean useFull = full && !fullResetSent;
        if (useFull) {
            pulseFull = true;
            fullResetSent = true;
        } else {
            pulseRecalibrate = true;
        }
        zeros++;
        zeroInFlight = true;
        zeroIsFull = useFull;
        zeroIsRecovery = recovery;
        zeroRequestNs = ctx.nowNs;
        zeroResetCount = odo.resetCount;
        zeroSawNotReady = false;
        winValid = false;
        out.zeroStartEvent = true;
        if (!recovery && state != GyroState.DRIFTING) {
            state = GyroState.ZEROING;
        }
    }

    private void landing(OdometryInputs odo, LoopContext ctx, LocSignals sig) {
        if (odo.status != OdometryInputs.Status.READY) {
            zeroSawNotReady = true;
            return;
        }
        double since = (ctx.nowNs - zeroRequestNs) * 1e-9;
        boolean evidence = odo.resetCount != zeroResetCount || zeroSawNotReady;
        if (!(since >= ZERO_MIN_S && evidence) && since < ZERO_TIMEOUT_S) {
            return;
        }
        zeroInFlight = false;
        zeroLandedNs = ctx.nowNs;
        everZeroed = true;
        out.zeroDoneEvent = true;
        out.fullReset = zeroIsFull;
        if (zeroIsRecovery) {
            if (sig != null) {
                sig.headingSuspect = false; // 6.6.7: the still re-zero clears SUSPECT
            }
            return;
        }
        if (!seedValid) {
            seedValid = true;
            seedX = odo.xMm * 0.001;
            seedY = odo.yMm * 0.001;
            seedTurn = 0.0;
        }
        lastHeadingValid = false; // the zero may step the heading: never count that step as a turn
        if (state == GyroState.ZEROING && driftStreak == 0 && out.disabled) {
            state = GyroState.OK;
        }
        if (started && state == GyroState.ZEROING && driftStreak == 0) {
            // An INIT zero that lands after START (START pressed while it was in flight; StartAssert re-takes the
            // offset): no still window is left for the drift check, so it counts as OK unchecked rather than holding
            // AUTO on GATE_GYRO for the whole period (M3 integration, docs/m3/M3-REPORT.md).
            state = GyroState.OK;
        }
    }

    private void trackSeed(OdometryInputs odo) {
        if (!seedValid || started || odo.status != OdometryInputs.Status.READY || zeroInFlight) {
            lastHeadingValid = false;
            return;
        }
        if (lastHeadingValid) {
            seedTurn += Angles.error(lastHeading, odo.headingRad);
        }
        lastHeading = odo.headingRad;
        lastHeadingValid = true;
        double dx = odo.xMm * 0.001 - seedX;
        double dy = odo.yMm * 0.001 - seedY;
        double tol = view.getDouble(slotMovedPos);
        boolean moved = dx * dx + dy * dy > tol * tol
                || Math.abs(seedTurn) > Math.toRadians(view.getDouble(slotMovedHeading));
        if (moved && !movedAfterSeed) {
            movedAfterSeed = true;
            out.movedEvent = true;
        }
    }

    private void publish(LocSignals sig) {
        out.state = state;
        out.armed = armed;
        out.zeroing = zeroInFlight;
        out.movedAfterSeed = movedAfterSeed;
        out.driftRadPerS = driftRadPerS;
        out.driftStreak = driftStreak;
        out.zeros = zeros;
        if (sig == null) {
            return;
        }
        sig.gyroState = state;
        if (out.zeroStartEvent) {
            sig.raise(LocSignals.EVT_GYRO_ZERO_START);
        }
        if (out.zeroDoneEvent) {
            sig.raise(LocSignals.EVT_GYRO_ZERO_DONE);
        }
        if (out.driftEvent) {
            sig.raise(LocSignals.EVT_GYRO_DRIFT);
        }
        if (out.refusedEvent) {
            sig.raise(LocSignals.EVT_GYRO_REFUSED);
        }
        if (out.movedEvent) {
            sig.raise(LocSignals.EVT_ROBOT_MOVED_AFTER_SEED);
        }
    }
}
