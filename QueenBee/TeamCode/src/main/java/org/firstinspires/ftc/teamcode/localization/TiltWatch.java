package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;

/**
 * The tilt watch and the IMU burst (LOCALIZATION.md 6.5 [A]; championship L3 and 9.8). The Pinpoint pods are unpowered
 * dead wheels: a bump or a ball under a wheel lifts a pod, which then under-counts. So a tilt raises the odometry's process
 * noise and pauses tag frames; it never scales the odometry steps.
 * <ul>
 *   <li><b>Bump</b> ({@link #bump}): the Pinpoint velocity changes faster than {@code Loc.BUMP_ACCEL_MPS2} or its turn rate
 *       faster than {@code Loc.BUMP_ALPHA_RADPS2} between two readings (6.2).</li>
 *   <li><b>Burst</b>: the IMU is read every loop for {@code Loc.IMU_BURST_S} after a bump, after a routine sample over
 *       {@code Loc.TILT_ON_DEG}, and while any other owner asks ({@code burstRequests}); it is extended while the robot is
 *       not level. {@link #burstWanted()} is read by the IMU slot logic for the next loop.</li>
 *   <li><b>Tilt</b> = {@code acos(cos(dPitch) cos(dRoll))} from the level reference (INIT confirm, hand-off);
 *       {@code tiltRate} = the largest pitch or roll rate between burst samples over the last {@link #RATE_WINDOW_S}.</li>
 *   <li><b>States</b>: {@link TiltState#TILTED} over {@code TILT_ON_DEG}; back to {@link TiltState#LEVEL} only after
 *       {@code Loc.TILT_OFF_HOLD_S} under {@code TILT_OFF_DEG}; {@link TiltState#TILT_UNKNOWN} when a burst saw no fresh IMU
 *       sample for {@link #SILENT_S}, or a burst is wanted with no IMU. Never LEVEL from silence: leaving TILT_UNKNOWN
 *       takes the same level hold on fresh samples (fails closed).</li>
 *   <li><b>Tilt factor</b> (0 to 1, {@code PoseUncertainty.predict}): {@code min(1, tilt / TILT_FULL_DEG)} while TILTED, 1
 *       while TILT_UNKNOWN, 0 when LEVEL; {@link #positionVarianceM2} is the per-step noise {@code (ds x factor)^2}.</li>
 * </ul>
 * Pure Java, SI, {@code StrictMath} for the trigonometry, no allocation after construction.
 */
public final class TiltWatch {
    /** Fresh-sample silence during a burst that makes the tilt unknown (s; 6.5). */
    public static final double SILENT_S = 0.5;
    /** The tilt-rate window (s; 6.5). */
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
    private final TuningView view;
    private final int slotBurstS;
    private final int slotOn;
    private final int slotOff;
    private final int slotFull;
    private final int slotBumpAccel;
    private final int slotBumpAlpha;
    private final int slotOffHold;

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

    /** A watch over this tuning view (slots looked up once here). */
    public TiltWatch(TuningView view) {
        this.view = view;
        slotBurstS = OdometryGuard.slot(view, "Loc.IMU_BURST_S");
        slotOn = OdometryGuard.slot(view, "Loc.TILT_ON_DEG");
        slotOff = OdometryGuard.slot(view, "Loc.TILT_OFF_DEG");
        slotFull = OdometryGuard.slot(view, "Loc.TILT_FULL_DEG");
        slotBumpAccel = OdometryGuard.slot(view, "Loc.BUMP_ACCEL_MPS2");
        slotBumpAlpha = OdometryGuard.slot(view, "Loc.BUMP_ALPHA_RADPS2");
        slotOffHold = OdometryGuard.slot(view, "Loc.TILT_OFF_HOLD_S");
    }

    /** This watch's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /** The level reference: pitch and roll with the robot still on the tiles (INIT confirm, hand-off). */
    public void setLevelReference(double pitchRad, double rollRad) {
        levelPitch = pitchRad;
        levelRoll = rollRad;
    }

    /** A new OpMode. */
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

    /**
     * The bump test of 6.2 on an accepted Pinpoint reading: the velocity changed faster than {@code BUMP_ACCEL_MPS2} or the
     * turn rate faster than {@code BUMP_ALPHA_RADPS2} since the last accepted reading.
     *
     * @param odo      this loop's Pinpoint inputs
     * @param accepted {@code OdometryGuard} accepted it (a refused reading is never a bump)
     */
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
                hit = accel > view.getDouble(slotBumpAccel) || alpha > view.getDouble(slotBumpAlpha);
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
     * @param imu           this loop's logged hub IMU inputs
     * @param bump          a bump was seen this loop ({@link #bump})
     * @param burstRequests other owners asking for a burst this loop (collect legs, spill sweeps, an armed shot)
     * @param ctx           this loop's time
     * @param sig           the guards' signals (may be null in a bare test)
     */
    public void process(ImuInputs imu, boolean bump, int burstRequests, LoopContext ctx, LocSignals sig) {
        long now = ctx.nowNs;
        long burstNs = (long) (view.getDouble(slotBurstS) * 1e9);
        double on = Math.toRadians(view.getDouble(slotOn));
        double off = Math.toRadians(view.getDouble(slotOff));
        out.bumpEvent = bump;

        boolean imuThere = imu != null && imu.connected;
        boolean fresh = imuThere && imu.fresh;
        if (fresh) {
            tilt = tiltOf(imu.pitchRad, imu.rollRad);
            rate(imu, now);
            lastFreshNs = now;
            haveFresh = true;
        }

        boolean trigger = bump || burstRequests > 0 || (fresh && !burst && tilt > on);
        if (trigger) {
            startBurst(now, burstNs);
        }

        // State from the fresh sample (hysteresis), then the silence rule (fails closed).
        if (fresh) {
            if (tilt > on) {
                state = TiltState.TILTED;
                below = false;
            } else if (tilt < off) {
                if (!below) {
                    below = true;
                    belowSinceNs = now;
                }
                if (state != TiltState.LEVEL && (now - belowSinceNs) * 1e-9 + 1e-9 >= view.getDouble(slotOffHold)) {
                    state = TiltState.LEVEL;
                }
            } else {
                below = false; // between the thresholds: keep the state (hysteresis)
            }
        }
        if (burst) {
            boolean silent = !imuThere || !haveFresh || (now - Math.max(lastFreshNs, burstStartNs)) * 1e-9 >= SILENT_S;
            if (!imuThere || silent) {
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
        if (sig != null) {
            sig.tiltState = state;
            sig.tiltRad = tilt;
            sig.tiltRateRadPerS = out.tiltRateRadPerS;
            sig.tiltFactor = out.tiltFactor;
            sig.imuBurst = fresh && imu.burst;
            sig.burstWanted = burst;
        }
    }

    /** True while the burst is on: the IMU slot logic reads the IMU every loop next loop. */
    public boolean burstWanted() {
        return burst;
    }

    /** The odometry noise factor (0 to 1) for {@code PoseUncertainty.predict}. */
    public double factor() {
        switch (state) {
            case TILTED:
                double full = Math.toRadians(view.getDouble(slotFull));
                return full > 0.0 ? Math.min(1.0, tilt / full) : 1.0;
            case TILT_UNKNOWN:
                return 1.0;
            default:
                return 0.0;
        }
    }

    /** The extra position variance of one odometry step of {@code stepM} meters: {@code (ds x factor)^2} (m^2). */
    public double positionVarianceM2(double stepM) {
        double e = stepM * factor();
        return e * e;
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
