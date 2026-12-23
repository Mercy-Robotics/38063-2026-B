package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The measured main-shaft speed that every wheel gate reads: a 2-state Kalman filter on speed and load torque, driven
 * by the commanded motor volts. It corrects with the encoder position (count quantization plus read-time jitter) and
 * the hub's velocity register. A refused input leaves the state and its age, so a stale observer closes the gate.
 */
public final class WheelSpeedObserver {
    /** Encoder counts per main-shaft turn. */
    public static final double COUNTS_PER_REV = QbConfig.Shooter.MAIN_COUNTS_PER_REV;
    private static final double RAD_PER_COUNT = 2.0 * Math.PI / COUNTS_PER_REV;
    private static final double NOMINAL_V = 12.0;

    /** kg m^2. */
    private static final double INERTIA = QbConfig.Shooter.INERTIA_MAIN_KG_M2;
    private static final double MOTOR_PER_MAIN = 1.0 / QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;

    private final ShotParams params;

    private double omega;
    private double load;
    private double p11;
    private double p12;
    private double p22;
    private boolean started;
    private long lastCounts;
    private double lastInputS = Double.NaN;
    private int updates;

    public WheelSpeedObserver(ShotParams params) {
        this.params = params;
        reset(0.0);
    }

    /** Starts over with a wide speed and load uncertainty. */
    public void reset(double omegaRadPerS) {
        omega = omegaRadPerS;
        load = 0.0;
        p11 = 100.0 * 100.0;
        p12 = 0.0;
        p22 = 0.05 * 0.05;
        started = false;
        lastInputS = Double.NaN;
        updates = 0;
    }

    /** N m on the main shaft. */
    private double torquePerVolt() {
        return MOTOR_PER_MAIN * params.motorStallNm / NOMINAL_V;
    }

    /** 1/s. */
    public double decayRatePerS() {
        double ke = NOMINAL_V / QbConfig.Shooter.MOTOR_FREE_RAD_PER_S;
        return torquePerVolt() * ke * MOTOR_PER_MAIN / INERTIA;
    }

    /** rad/s^2. */
    public double accel(double volts, double omegaRadPerS, double loadNm) {
        double drag = omegaRadPerS > 0.0 ? params.flywheelDragNm : omegaRadPerS < 0.0 ? -params.flywheelDragNm : 0.0;
        return (torquePerVolt() * volts - INERTIA * decayRatePerS() * omegaRadPerS - drag - loadNm) / INERTIA;
    }

    /**
     * One loop. {@code cmdVolts} was held over {@code dtS}; {@code hubVelCps} may be NaN. False (and no change) for a
     * non-finite volts or time, or a step that is not positive.
     */
    public boolean update(double cmdVolts, long encoderCounts, double hubVelCps, double dtS, double nowS) {
        if (!Double.isFinite(cmdVolts) || !Double.isFinite(dtS) || !Double.isFinite(nowS) || !(dtS > 0.0)) {
            return false;
        }
        if (!started) {
            started = true;
            lastCounts = encoderCounts;
            lastInputS = nowS;
            if (Double.isFinite(hubVelCps)) {
                omega = hubVelCps * RAD_PER_COUNT;
                p11 = sq(params.obsHubVelSdCps * RAD_PER_COUNT);
            }
            updates++;
            return true;
        }
        double a = decayRatePerS();
        double f11 = 1.0 - dtS * a;
        double f12 = -dtS / INERTIA;
        double omegaPred = omega + dtS * accel(cmdVolts, omega, load);
        double q11 = sq(params.obsSpeedQ * dtS);
        double q22 = sq(params.obsLoadQ * dtS);
        double n11 = f11 * f11 * p11 + 2.0 * f11 * f12 * p12 + f12 * f12 * p22 + q11;
        double n12 = f11 * p12 + f12 * p22;
        double n22 = p22 + q22;
        double omegaStart = omega;
        omega = omegaPred;
        p11 = n11;
        p12 = n12;
        p22 = n22;
        // The mean speed over the step is taken as the speed at its middle, which biases it by under 0.1%.
        long dc = encoderCounts - lastCounts;
        lastCounts = encoderCounts;
        double meanMeas = dc * RAD_PER_COUNT / dtS;
        double predMean = 0.5 * (omegaStart + omega);
        double cps = Math.abs(predMean) / RAD_PER_COUNT;
        double jitter = cps * params.obsReadTimeSdS;
        double rPos = sq(RAD_PER_COUNT / dtS) * (1.0 / 6.0 + 2.0 * jitter * jitter);
        correct(meanMeas - predMean, rPos, 0.5);
        if (Double.isFinite(hubVelCps)) {
            correct(hubVelCps * RAD_PER_COUNT - omega, sq(params.obsHubVelSdCps * RAD_PER_COUNT), 1.0);
        }
        lastInputS = nowS;
        updates++;
        return true;
    }

    /**
     * The measurement is {@code h} times the speed. The position uses 0.5: the step's start is fixed, so only its end
     * moves.
     */
    private void correct(double innovation, double r, double h) {
        double hp11 = h * p11;
        double hp12 = h * p12;
        double s = h * hp11 + r;
        if (!(s > 0.0)) {
            return;
        }
        double k1 = hp11 / s;
        double k2 = hp12 / s;
        omega += k1 * innovation;
        load += k2 * innovation;
        double n11 = p11 - k1 * hp11;
        double n12 = p12 - k1 * hp12;
        double n22 = p22 - k2 * hp12;
        p11 = n11;
        p12 = n12;
        p22 = n22;
    }

    private static double sq(double v) {
        return v * v;
    }

    public double radPerS() {
        return omega;
    }

    /** Variance over speed squared; infinite at rest. */
    public double varRel() {
        return omega == 0.0 ? Double.POSITIVE_INFINITY : p11 / (omega * omega);
    }

    /**
     * The speed after {@code tauS} at constant volts and load: the model's exact solution, since one Euler step is
     * about 1% off.
     */
    public double predictAtRelease(double cmdVolts, double tauS) {
        if (!(tauS > 0.0)) {
            return omega;
        }
        double a = decayRatePerS();
        double drag = omega > 0.0 ? params.flywheelDragNm : 0.0;
        double omegaInf = (torquePerVolt() * cmdVolts - drag - load) / (INERTIA * a);
        return omegaInf + (omega - omegaInf) * StrictMath.exp(-a * tauS);
    }

    /** Seconds since the last accepted input; infinite before the first. */
    public double inputAgeS(double nowS) {
        return Double.isNaN(lastInputS) ? Double.POSITIVE_INFINITY : nowS - lastInputS;
    }

    public int updates() {
        return updates;
    }
}
