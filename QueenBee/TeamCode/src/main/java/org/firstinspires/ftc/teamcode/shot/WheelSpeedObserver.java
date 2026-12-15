package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The main-shaft speed every wheel gate reads (SHOT-PHYSICS.md 5.4; never the setpoint): a 2-state Kalman filter on
 * (omega_m, load torque) driven by the commanded motor volts,
 * <pre>
 * J omega_dot = N (Kt/R) (V - Ke N omega) - drag - tau_load,     tau_load a random walk
 * </pre>
 * with N = motor turns per main turn, Kt/R = stall torque / 12 V, Ke = 12 V / motor free speed. Two measurements from the
 * one bulk read: the encoder position (its change over the loop, 42 counts per main turn; noise = quantization
 * {@code 1/6 count^2} for a difference plus the read-time jitter {@code 2 (counts/s x sigma_t)^2}) and, when given, the
 * hub's velocity register (counts/s, its own noise). Pure and allocation-free; a non-finite input or a non-positive
 * time step is refused and leaves the state (and its age) as it was, so a stale observer fails the gate closed.
 * <p>
 * {@link #predictAtRelease} runs the model forward over tau with the commanded volts and the load estimate. It uses the
 * model's exact solution for constant volts (one {@code StrictMath.exp}), not 5.4's single Euler step: with the motor's
 * 0.6 s time constant one Euler step over 0.12 s is off by about 1% of the gap to the end speed (a deviation noted in
 * docs/m4/handoffs-m4-core.md).
 * <p>
 * KINETIC-GAP G32: replace with Kinetic's flywheel observer when a pin ships it (Kinetic's final answers plan it for
 * 2.x); until then this is the team's observer, and its speed and variance are logged with the shot inputs.
 */
public final class WheelSpeedObserver {
    /** Encoder counts per main-shaft turn. */
    public static final double COUNTS_PER_REV = QbConfig.Shooter.MAIN_COUNTS_PER_REV;
    private static final double RAD_PER_COUNT = 2.0 * Math.PI / COUNTS_PER_REV;
    private static final double NOMINAL_V = 12.0;

    private final ShotParams params;
    /** Main-shaft inertia (kg m^2), motor turns per main turn, motor free speed at 12 V (rad/s). */
    private final double inertia;
    private final double motorPerMain;
    private final double motorFreeRadPerS;

    // state and covariance
    private double omega;
    private double load;
    private double p11;
    private double p12;
    private double p22;
    private boolean started;
    private long lastCounts;
    private double lastInputS = Double.NaN;
    private int updates;

    /** The robot's flywheel from {@code QbConfig.Shooter}. */
    public WheelSpeedObserver(ShotParams params) {
        this(params, QbConfig.Shooter.INERTIA_MAIN_KG_M2, 1.0 / QbConfig.Shooter.MAIN_PER_MOTOR_RATIO,
                QbConfig.Shooter.MOTOR_FREE_RAD_PER_S);
    }

    /** Explicit plant numbers (tests). */
    public WheelSpeedObserver(ShotParams params, double inertiaKgM2, double motorTurnsPerMainTurn,
                              double motorFreeRadPerS) {
        this.params = params;
        this.inertia = inertiaKgM2;
        this.motorPerMain = motorTurnsPerMainTurn;
        this.motorFreeRadPerS = motorFreeRadPerS;
        reset(0.0);
    }

    /** Starts over at a known speed (rad/s), with a wide speed and load uncertainty. */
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

    /** Kt/R on the main shaft per volt: N stall / 12 (N m per V). */
    private double torquePerVolt() {
        return motorPerMain * params.motorStallNm / NOMINAL_V;
    }

    /** The speed decay rate a = N^2 Kt Ke / (R J) (1/s). */
    public double decayRatePerS() {
        double ke = NOMINAL_V / motorFreeRadPerS;
        return torquePerVolt() * ke * motorPerMain / inertia;
    }

    /** The modeled angular acceleration (rad/s^2) at volts, speed, and load. */
    public double accel(double volts, double omegaRadPerS, double loadNm) {
        double drag = omegaRadPerS > 0.0 ? params.flywheelDragNm : omegaRadPerS < 0.0 ? -params.flywheelDragNm : 0.0;
        return (torquePerVolt() * volts - inertia * decayRatePerS() * omegaRadPerS - drag - loadNm) / inertia;
    }

    /**
     * One loop with the position measurement only (5.4's {@code update(cmdVolts, encoderCounts, dtS)}).
     */
    public boolean update(double cmdVolts, long encoderCounts, double dtS, double nowS) {
        return update(cmdVolts, encoderCounts, Double.NaN, dtS, nowS);
    }

    /**
     * One loop: predicts over {@code dtS} with {@code cmdVolts} (the volts commanded over that interval), then corrects
     * with the encoder position and, when finite, the hub velocity register {@code hubVelCps}. Returns false (and
     * changes nothing) for a non-finite volts, time, or a non-positive step.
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
        // predict
        double a = decayRatePerS();
        double f11 = 1.0 - dtS * a;
        double f12 = -dtS / inertia;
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
        // position: the mean speed over the step, taken as the speed at its middle (H = [0.5 (1 + f11), 0.5 f12] is
        // close to [1, 0] at loop rates; the plain form keeps the filter simple and its bias under 0.1%)
        long dc = encoderCounts - lastCounts;
        lastCounts = encoderCounts;
        double meanMeas = dc * RAD_PER_COUNT / dtS;
        double cps = Math.abs(0.5 * (omegaStart + omega)) / RAD_PER_COUNT;
        double jitter = cps * params.obsReadTimeSdS;
        double rPos = sq(RAD_PER_COUNT / dtS) * (1.0 / 6.0 + 2.0 * jitter * jitter);
        double predMean = 0.5 * (omegaStart + omega);
        correct(meanMeas - predMean, rPos, 0.5);
        if (Double.isFinite(hubVelCps)) {
            correct(hubVelCps * RAD_PER_COUNT - omega, sq(params.obsHubVelSdCps * RAD_PER_COUNT), 1.0);
        }
        lastInputS = nowS;
        updates++;
        return true;
    }

    /**
     * A scalar correction with measurement {@code H = [h, 0]} on a speed innovation (the position term uses h = 0.5 for
     * the mean of start and end; the start is fixed, so only the end carries the gain).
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

    /** Filtered main-shaft speed (rad/s). */
    public double radPerS() {
        return omega;
    }

    /** Estimated load torque (N m). */
    public double loadNm() {
        return load;
    }

    /** Relative variance of the speed, P11 / omega^2 (infinite at rest). */
    public double varRel() {
        return omega == 0.0 ? Double.POSITIVE_INFINITY : p11 / (omega * omega);
    }

    /** Speed variance P11 ((rad/s)^2). */
    public double varRadPerS2() {
        return p11;
    }

    /**
     * The speed the ball will meet {@code tauS} from now with {@code cmdVolts} held and the current load: the exact
     * solution {@code omega_inf + (omega - omega_inf) exp(-a tau)} of the linear model (5.4).
     */
    public double predictAtRelease(double cmdVolts, double tauS) {
        if (!(tauS > 0.0)) {
            return omega;
        }
        double a = decayRatePerS();
        double drag = omega > 0.0 ? params.flywheelDragNm : 0.0;
        double omegaInf = (torquePerVolt() * cmdVolts - drag - load) / (inertia * a);
        return omegaInf + (omega - omegaInf) * StrictMath.exp(-a * tauS);
    }

    /** Seconds since the last accepted input (infinite before the first). */
    public double inputAgeS(double nowS) {
        return Double.isNaN(lastInputS) ? Double.POSITIVE_INFINITY : nowS - lastInputS;
    }

    /** True when an input was accepted within {@code maxAgeS} of {@code nowS} and the filter has a speed. */
    public boolean fresh(double nowS, double maxAgeS) {
        return updates >= 2 && inputAgeS(nowS) <= maxAgeS;
    }

    /** Accepted updates since the last reset. */
    public int updates() {
        return updates;
    }
}
