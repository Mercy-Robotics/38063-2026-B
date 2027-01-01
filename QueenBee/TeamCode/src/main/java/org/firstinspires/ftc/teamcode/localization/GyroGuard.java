package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The Pinpoint gyro zero, taken only while the robot is still: a zero taken while it moves bakes that turn rate into the
 * gyro bias, and the heading then drifts for the whole match while the device still says READY.
 * <ul>
 *   <li>Armed by the INIT confirm. Still means both pods and the hub IMU still over one window: a carried robot has still
 *       pods but a turning IMU. With no healthy IMU the pods alone decide.</li>
 *   <li>The first zero is the full {@code requestResetPosAndImu} (the one position write), every later one
 *       {@code requestRecalibrateImu}. Each request is a one-loop pulse.</li>
 *   <li>Every later still window in INIT checks the drift. A failed check re-zeros at once; {@code GYRO_MAX_ZEROS}
 *       failures in a row refuse until a new INIT confirm. Movement and then stillness re-zeros too.</li>
 *   <li>After START nothing is zeroed, except once while the heading is SUSPECT and the robot is commanded still and
 *       still.</li>
 *   <li>A drive command before a zero has landed makes the heading SUSPECT: the gyro may have calibrated on the move.</li>
 * </ul>
 */
public final class GyroGuard {
    /** Pods may move at most this in the still window. */
    private static final int GYRO_STILL_TICKS = 8;
    /** Hub IMU yaw rate under this counts as still. */
    private static final double GYRO_STILL_IMU_DPS = 0.5;
    /** Still this long before a zero. */
    private static final double GYRO_STILL_S = 1.0;
    /** Heading drift over a still second above this fails the drift check. */
    private static final double GYRO_DRIFT_MAX_DPS = 0.3;
    /** Drifting zeros in a row before GYRO_REFUSED. */
    private static final int GYRO_MAX_ZEROS = 3;
    /** TEST BUILDS ONLY (ignored while MATCH_LOCK is on): zero at the INIT confirm, moving or not, with no drift check. */
    public boolean disabled = false;
    /** Pod motion since the seed over this is ROBOT_MOVED_AFTER_SEED. */
    private static final double SEED_MOVED_M = 0.0762;
    /** Heading change since the seed over this is ROBOT_MOVED_AFTER_SEED. */
    private static final double SEED_MOVED_RAD = Math.toRadians(5.0);
    /** After START, a SUSPECT heading re-zeros only after this long commanded still and still. */
    private static final double GYRO_RECOVERY_STILL_S = 1.5;

    /** A zero is not judged as landed before this (s); the Pinpoint calibrates for about 0.25 s. */
    public static final double ZERO_MIN_S = 0.3;
    /** A zero with no landing evidence counts as landed after this (s); the drift check is the real proof. */
    public static final double ZERO_TIMEOUT_S = 2.0;
    /** A reset seen within this after the guard's own zero landed is that zero, not a restart (s). */
    public static final double ZERO_GRACE_S = 1.0;

    /** One loop's result, filled in place. */
    public static final class Out {
        /** This loop: a zero was requested. */
        public boolean zeroStartEvent;
        /** This loop: a drift check failed. */
        public boolean driftEvent;
        /** Latched until the next INIT confirm: the robot moved after the seed. */
        public boolean movedAfterSeed;
        /** The hub IMU took part in the stillness and drift rules. */
        public boolean imuUsed;
    }

    private final Out out = new Out();

    private boolean armed;
    private boolean started;
    private GyroState state = GyroState.WAITING_STILL;
    private boolean everZeroed;
    private boolean fullResetSent;
    private int driftStreak;
    private double driftRadPerS;
    private boolean refused;

    private boolean zeroInFlight;
    private boolean zeroIsRecovery;
    /** The drive was commanded while this zero was in flight. */
    private boolean zeroMoved;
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
    private double podTicksPerS;
    private double imuRateRadPerS;

    private double stillCommandedS;
    private boolean pinpointRestart;
    private boolean stillNow;
    private boolean guardOff;
    /** The {@code LocSignals} event bits of this loop. */
    private long events;

    public Out out() {
        return out;
    }

    /** The INIT confirm: arms the first zero, and starts over after REFUSED or a move after the seed. Ignored after START. */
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

    public void start() {
        started = true;
    }

    public void reset() {
        armed = false;
        started = false;
        state = GyroState.WAITING_STILL;
        everZeroed = false;
        fullResetSent = false;
        driftStreak = 0;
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

    /** {@code PinpointSetup} saw a restart: re-zero once still in INIT; after START the heading becomes SUSPECT. */
    public void pinpointRestarted() {
        pinpointRestart = true;
    }

    /** A zero is in flight (START waits for it). */
    public boolean zeroInProgress() {
        return zeroInFlight;
    }

    /** A full still window completed on this loop. */
    public boolean stillNow() {
        return stillNow;
    }

    public GyroState state() {
        return state;
    }

    /**
     * One loop: steps the still window, the zero, and the drift check, and sets this loop's zero pulse on {@code req}.
     *
     * @param driveCommandedStill every drive power this loop is exactly 0
     */
    public void process(OdometryInputs odo, ImuInputs imu, boolean imuHealthy, boolean driveCommandedStill,
                        LoopContext ctx, OdometryOutputs req, LocSignals sig) {
        out.zeroStartEvent = false;
        out.driftEvent = false;
        events = 0L;
        pulseFull = false;
        pulseRecalibrate = false;
        boolean imuOk = imu.connected && imuHealthy;
        out.imuUsed = imuOk;
        guardOff = !MatchLock.MATCH_LOCK && disabled;

        if (zeroInFlight && !driveCommandedStill && !zeroMoved) {
            zeroMoved = true;
            sig.headingSuspect = true;
            events |= LocSignals.EVT_HEADING_SUSPECT;
        }
        boolean ownZero = zeroInFlight || (ctx.nowNs - zeroLandedNs) * 1e-9 < ZERO_GRACE_S;
        sig.ownInitZero = ownZero && !zeroIsRecovery && !zeroMoved && !pinpointRestart;
        boolean foreignReset = pinpointRestart || (sig.resetSeen && !ownZero);
        if (started && foreignReset && !sig.headingSuspect) {
            sig.headingSuspect = true; // a power-up zero may have been taken while the robot moved
            events |= LocSignals.EVT_HEADING_SUSPECT;
        }
        if (!started && foreignReset && armed && !refused && everZeroed) {
            rezeroPending = true;
        }
        pinpointRestart = false;

        if (zeroInFlight) {
            landing(odo, ctx, sig);
        }
        trackSeed(odo);
        stillNow = window(odo, imu, imuOk, ctx);
        stillCommandedS = driveCommandedStill ? stillCommandedS + ctx.dtS : 0.0;

        if (guardOff) {
            if (armed && !everZeroed && !zeroInFlight && !started) {
                request(true, false, ctx, odo);
            }
        } else if (!started) {
            if (armed && !refused && !zeroInFlight && stillNow) {
                onStillWindow(odo, imuOk, ctx);
            }
        } else if (sig.headingSuspect && !zeroInFlight && stillNow
                && stillCommandedS + 1e-9 >= GYRO_RECOVERY_STILL_S) {
            request(false, true, ctx, odo); // the one zero allowed after START
        }

        req.requestResetPosAndImu = pulseFull;
        req.requestRecalibrateImu = pulseRecalibrate;
        if (refused) {
            state = GyroState.REFUSED;
        }
        out.movedAfterSeed = movedAfterSeed;
        sig.gyroState = state;
        sig.raise(events);
    }

    /** The INIT line, for example {@code Gyro: OK, drift 0.02 deg/s}. Does not allocate. */
    public void statusLine(StringBuilder sb) {
        sb.append("Gyro: ");
        if (guardOff) {
            sb.append("GUARD OFF (test build), ");
        }
        if (!armed && !everZeroed) {
            sb.append("waiting for INIT confirm (hands off, hold RS 1 s)");
            return;
        }
        switch (state) {
            case WAITING_STILL:
                sb.append("waiting for still (pods ");
                appendFixed(sb, podTicksPerS, 0);
                sb.append(" ticks/s, ");
                if (out.imuUsed) {
                    sb.append("IMU ");
                    appendFixed(sb, Math.toDegrees(imuRateRadPerS), 1);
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
                sb.append(" deg/s, zero ").append(driftStreak + 1).append(" of ").append(GYRO_MAX_ZEROS);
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

    /** The "moved after the INIT confirm" line, or nothing. */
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

    /** A complete still window in INIT, armed, no zero in flight. */
    private void onStillWindow(OdometryInputs odo, boolean imuOk, LoopContext ctx) {
        if (!everZeroed) {
            request(true, false, ctx, odo);
            return;
        }
        if (rezeroPending) {
            rezeroPending = false;
            request(false, false, ctx, odo);
            return;
        }
        double dPinpoint = Angles.error(winHeading0, odo.headingRad);
        double rate = Math.abs(dPinpoint) / GYRO_STILL_S;
        double limit = Math.toRadians(GYRO_DRIFT_MAX_DPS);
        boolean pass = rate < limit;
        if (pass && imuOk && winImuYawSet) {
            double dImu = Angles.error(winImuYaw0, lastImuYaw);
            pass = Math.abs(dPinpoint - dImu) / GYRO_STILL_S < limit;
        }
        driftRadPerS = rate;
        if (pass) {
            driftStreak = 0;
            state = imuOk ? GyroState.OK : GyroState.NO_IMU_PODS_ONLY;
            return;
        }
        out.driftEvent = true;
        events |= LocSignals.EVT_GYRO_DRIFT;
        driftStreak++;
        if (driftStreak >= GYRO_MAX_ZEROS) {
            refused = true;
            state = GyroState.REFUSED;
            events |= LocSignals.EVT_GYRO_REFUSED;
            return;
        }
        state = GyroState.DRIFTING;
        request(false, false, ctx, odo); // re-zero at once: the robot is still
    }

    /** Steps the still window; true when a full still window completed on this loop. */
    private boolean window(OdometryInputs odo, ImuInputs imu, boolean imuOk, LoopContext ctx) {
        if (imuOk && imu.fresh) {
            lastImuYaw = imu.yawRad;
        }
        if (odo.status == OdometryInputs.Status.FAULT_BAD_READ && !zeroInFlight) {
            return false; // a failed CRC read holds the last pose: skip the sample, keep the window
        }
        if (odo.status != OdometryInputs.Status.READY || zeroInFlight) {
            winValid = false;
            podTicksPerS = 0.0;
            return false;
        }
        if (!winValid || winRestart || winImu != imuOk) {
            winRestart = false;
            openWindow(odo, imu, imuOk, ctx);
            return false;
        }
        double elapsed = (ctx.nowNs - winStartNs) * 1e-9;
        int podMove = Math.max(Math.abs(odo.xPodTicks - winX0), Math.abs(odo.yPodTicks - winY0));
        podTicksPerS = elapsed > 0 ? podMove / Math.max(elapsed, 1e-3) : 0.0;
        boolean moving = podMove > GYRO_STILL_TICKS;
        if (imuOk) {
            double stillRate = Math.toRadians(GYRO_STILL_IMU_DPS);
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
            imuRateRadPerS = winImuMaxRate;
            if (winImuMaxRate >= stillRate) {
                moving = true;
            } else if (elapsed + 1e-9 >= GYRO_STILL_S && winImuYawSet
                    && Math.abs(Angles.error(winImuYaw0, lastImuYaw)) > stillRate * elapsed) {
                moving = true; // a slow carried turn the rate samples missed: the yaw moved over the window
            }
        } else {
            imuRateRadPerS = 0.0;
        }
        if (moving) {
            if (everZeroed && !started) {
                rezeroPending = true;
            }
            openWindow(odo, imu, imuOk, ctx);
            return false;
        }
        if (elapsed + 1e-9 >= GYRO_STILL_S) {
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
        zeroInFlight = true;
        zeroIsRecovery = recovery;
        zeroMoved = false;
        zeroRequestNs = ctx.nowNs;
        zeroResetCount = odo.resetCount;
        zeroSawNotReady = false;
        winValid = false;
        out.zeroStartEvent = true;
        events |= LocSignals.EVT_GYRO_ZERO_START;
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
        events |= LocSignals.EVT_GYRO_ZERO_DONE;
        if (zeroIsRecovery) {
            sig.headingSuspect = zeroMoved;
            return;
        }
        if (!seedValid) {
            seedValid = true;
            seedX = odo.xMm * 0.001;
            seedY = odo.yMm * 0.001;
            seedTurn = 0.0;
        }
        lastHeadingValid = false; // the zero may step the heading: never count that step as a turn
        // An INIT zero that lands after START has no still window left for its drift check: it counts as OK unchecked
        // rather than holding AUTO on GATE_GYRO for the whole period.
        if ((guardOff || started) && state == GyroState.ZEROING && driftStreak == 0) {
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
        boolean moved = dx * dx + dy * dy > SEED_MOVED_M * SEED_MOVED_M || Math.abs(seedTurn) > SEED_MOVED_RAD;
        if (moved && !movedAfterSeed) {
            movedAfterSeed = true;
            events |= LocSignals.EVT_ROBOT_MOVED_AFTER_SEED;
        }
    }
}
