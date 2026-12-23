package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;

/**
 * The tilt watch and the IMU burst. The odometry pods are dead wheels: a bump or a ball under a drive wheel lifts a pod,
 * which then under-counts. A tilt raises the odometry's process noise and pauses tag frames; it never scales the odometry.
 * <ul>
 *   <li>The IMU is read every loop for {@code IMU_BURST_S} after a bump or a routine sample over {@code TILT_ON_RAD}, and
 *       for as long as the robot is not level.</li>
 *   <li>A burst with no fresh sample for {@link #SILENT_S}, or with no IMU, gives {@link TiltState#TILT_UNKNOWN}: silence
 *       never reads as LEVEL.</li>
 * </ul>
 */
public final class TiltWatch {
    /** IMU read every loop this long after a bump. */
    private static final double IMU_BURST_S = 0.5;
    /** Tilt over this is TILTED. */
    private static final double TILT_ON_RAD = Math.toRadians(2.0);
    /** Tilt under this (for the hold time) is LEVEL again. */
    private static final double TILT_OFF_RAD = Math.toRadians(1.2);
    /** Tilt where the odometry noise reaches its full step (about where a pod leaves the tile). */
    private static final double TILT_FULL_RAD = Math.toRadians(4.0);
    /** A velocity change faster than this starts the IMU burst. */
    private static final double BUMP_ACCEL_MPS2 = 8.0;
    /** A turn-rate change faster than this starts the IMU burst. */
    private static final double BUMP_ALPHA_RADPS2 = 30.0;
    /** Tilt must stay under the off limit this long. */
    private static final double TILT_OFF_HOLD_S = 0.2;

    /** Fresh-sample silence during a burst that makes the tilt unknown (s). */
    public static final double SILENT_S = 0.5;
    /** The tilt-rate window (s). */
    public static final double RATE_WINDOW_S = 0.3;
    /** Ring size for the rate window (burst samples arrive at most once a loop). */
    static final int RATE_RING = 32;

    /** One loop's result, filled in place. */
    public static final class Out {
        public TiltState state = TiltState.LEVEL;
        /** Tilt from the level reference (rad; the last fresh value). */
        public double tiltRad;
        /** The largest pitch or roll rate over the last 0.3 s of burst samples (rad/s). */
        public double tiltRateRadPerS;
        /** 0 to 1 (see the class comment). */
        public double tiltFactor;
        /** The burst is on (the IMU is read every loop). */
        public boolean burst;
        /** A bump was seen this loop. */
        public boolean bumpEvent;
    }

    private final Out out = new Out();

    private double levelPitch;
    private double levelRoll;
    private TiltState state = TiltState.LEVEL;
    private double tilt;
    private boolean burst;
    private long burstUntilNs;
    private long burstStartNs;
    private long lastFreshNs;
    private boolean haveFresh;
    private long belowSinceNs;
    private boolean below;

    private final double[] rateValue = new double[RATE_RING];
    private final long[] rateNs = new long[RATE_RING];
    private int rateHead;
    private int rateSize;
    private boolean havePrevSample;
    private double prevPitch;
    private double prevRoll;
    private long prevSampleNs;

    private boolean haveVel;
    private double lastVx;
    private double lastVy;
    private double lastOmega;
    private long lastVelNs;

    public Out out() {
        return out;
    }

    /** Sets the level reference; call with the robot still on the tiles. */
    public void setLevelReference(double pitchRad, double rollRad) {
        levelPitch = pitchRad;
        levelRoll = rollRad;
    }

    public void reset() {
        state = TiltState.LEVEL;
        tilt = 0.0;
        burst = false;
        haveFresh = false;
        below = false;
        rateHead = 0;
        rateSize = 0;
        havePrevSample = false;
        haveVel = false;
        levelPitch = 0.0;
        levelRoll = 0.0;
    }

    /** True when the velocity or turn rate changed faster than the bump limits since the last accepted reading. */
    public boolean bump(OdometryInputs odo, boolean accepted) {
        if (!accepted) {
            return false;
        }
        double vx = odo.vxMmPerS * 0.001;
        double vy = odo.vyMmPerS * 0.001;
        double w = odo.omegaRadPerS;
        boolean hit = false;
        if (haveVel) {
            double dt = (odo.sampleNs - lastVelNs) * 1e-9;
            if (dt > 0.0) {
                double dvx = vx - lastVx;
                double dvy = vy - lastVy;
                double accel = Math.sqrt(dvx * dvx + dvy * dvy) / dt;
                double alpha = Math.abs(w - lastOmega) / dt;
                hit = accel > BUMP_ACCEL_MPS2 || alpha > BUMP_ALPHA_RADPS2;
            }
        }
        haveVel = true;
        lastVx = vx;
        lastVy = vy;
        lastOmega = w;
        lastVelNs = odo.sampleNs;
        return hit;
    }

    /**
     * One loop: the burst window, the tilt from a fresh sample, and the state. Writes the tilt fields of {@code sig}.
     *
     * @param burstRequests other owners asking for a burst this loop
     */
    public void process(ImuInputs imu, boolean bump, int burstRequests, LoopContext ctx, LocSignals sig) {
        long now = ctx.nowNs;
        long burstNs = (long) (IMU_BURST_S * 1e9);
        out.bumpEvent = bump;

        boolean imuThere = imu.connected;
        boolean fresh = imuThere && imu.fresh;
        if (fresh) {
            tilt = tiltOf(imu.pitchRad, imu.rollRad);
            rate(imu, now);
            lastFreshNs = now;
            haveFresh = true;
        }

        if (bump || burstRequests > 0 || (fresh && !burst && tilt > TILT_ON_RAD)) {
            startBurst(now, burstNs);
        }

        // The state from the fresh sample, then the silence rule.
        if (fresh) {
            if (tilt > TILT_ON_RAD) {
                state = TiltState.TILTED;
                below = false;
            } else if (tilt < TILT_OFF_RAD) {
                if (!below) {
                    below = true;
                    belowSinceNs = now;
                }
                if (state != TiltState.LEVEL && (now - belowSinceNs) * 1e-9 + 1e-9 >= TILT_OFF_HOLD_S) {
                    state = TiltState.LEVEL;
                }
            } else {
                below = false; // between the thresholds: keep the state (hysteresis)
            }
        }
        if (burst) {
            if (!imuThere || !haveFresh || (now - Math.max(lastFreshNs, burstStartNs)) * 1e-9 >= SILENT_S) {
                state = TiltState.TILT_UNKNOWN;
                below = false;
            }
            if (state != TiltState.LEVEL) {
                burstUntilNs = Math.max(burstUntilNs, now + burstNs); // extended while not level
            }
            if (now >= burstUntilNs) {
                burst = false;
            }
        }

        out.state = state;
        out.tiltRad = tilt;
        out.tiltRateRadPerS = maxRate(now);
        out.tiltFactor = factor();
        out.burst = burst;
        sig.tiltState = state;
        sig.tiltRad = tilt;
        sig.tiltRateRadPerS = out.tiltRateRadPerS;
        sig.tiltFactor = out.tiltFactor;
        sig.imuBurst = fresh && imu.burst;
    }

    /** The IMU should be read every loop next loop. */
    public boolean burstWanted() {
        return burst;
    }

    /** The odometry noise factor: 0 when LEVEL, up to 1 at {@code TILT_FULL_RAD}, and 1 when unknown. */
    public double factor() {
        switch (state) {
            case TILTED:
                return Math.min(1.0, tilt / TILT_FULL_RAD);
            case TILT_UNKNOWN:
                return 1.0;
            default:
                return 0.0;
        }
    }

    private void startBurst(long now, long burstNs) {
        if (!burst) {
            burstStartNs = now;
        }
        burst = true;
        burstUntilNs = Math.max(burstUntilNs, now + burstNs);
    }

    private double tiltOf(double pitchRad, double rollRad) {
        double c = StrictMath.cos(pitchRad - levelPitch) * StrictMath.cos(rollRad - levelRoll);
        return StrictMath.acos(Math.max(-1.0, Math.min(1.0, c)));
    }

    private void rate(ImuInputs imu, long now) {
        if (havePrevSample && imu.burst) {
            double dt = (imu.sampleNs - prevSampleNs) * 1e-9;
            if (dt > 0.0) {
                double r = Math.max(Math.abs(imu.pitchRad - prevPitch), Math.abs(imu.rollRad - prevRoll)) / dt;
                rateValue[rateHead] = r;
                rateNs[rateHead] = now;
                rateHead = (rateHead + 1) % RATE_RING;
                if (rateSize < RATE_RING) {
                    rateSize++;
                }
            }
        }
        havePrevSample = true;
        prevPitch = imu.pitchRad;
        prevRoll = imu.rollRad;
        prevSampleNs = imu.sampleNs;
    }

    private double maxRate(long now) {
        double m = 0.0;
        long from = now - (long) (RATE_WINDOW_S * 1e9);
        for (int i = 0; i < rateSize; i++) {
            int k = (rateHead - 1 - i + RATE_RING) % RATE_RING;
            if (rateNs[k] < from) {
                break;
            }
            if (rateValue[k] > m) {
                m = rateValue[k];
            }
        }
        return m;
    }
}
