package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LinkWatch;
import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret controller: a Kinetic TURRET control in degrees with every goal unwrapped by {@link TurretWrap} first,
 * plus a field-lock feedforward and a taper. The taper caps the speed toward a soft limit so that the turret can run
 * on for the worst loop and then brake inside it; no power goes toward a limit at or past it. One power drives both
 * servos.
 */
public final class Turret {
    public static final double COUNTS_PER_DEG = QbConfig.Turret.COUNTS_PER_DEG;
    public static final double HARD_STOP_DEG = QbConfig.Turret.HARD_STOP_DEG;
    public static final double SOFT_LIMIT_DEG = QbConfig.Turret.SOFT_LIMIT_DEG;
    public static final double TOP_DEG_PER_S = QbConfig.Turret.SERVO_TOP_SPEED_DEG_PER_S;

    public enum Mode { OFF, POSITION, POWER }

    public double kP = 0.02 * VOLTS_PER_POWER;
    public double kI = 0.0;
    public double kD = 0.0006 * VOLTS_PER_POWER;
    public double kS = 0.06 * VOLTS_PER_POWER;
    /** Volts per deg/s, for the field-lock feedforward. */
    public double kV = 0.0;
    public double kA = 0.0;
    public double maxPower = 1.0;
    public double toleranceDeg = 0.5;
    /** The taper's braking deceleration (deg/s^2). */
    public double brakeDegPerS2 = 1200.0;
    /**
     * The speed full power can really give. Until measured: the servo's no-load 230 rpm through 2.75:1, so the taper
     * never lets the turret run faster than it thinks. MEASURE
     */
    public double freeDegPerS = 507.0;
    /** The taper zone next to a soft limit (deg). */
    public double taperZoneDeg = 30.0;
    /** The speed cap inside the taper zone (deg/s). */
    public double taperMaxDegPerS = 150.0;
    /** The largest turret rate of a moving shot, as a fraction of the top speed; it bounds the feedforward. */
    public double sotmMaxTurretRateFrac = 0.6;
    /** The longest loop (s). */
    public double loopWorstS = 0.040;
    /** Added while the Expansion Hub is lost and probed (s). VERIFY */
    public double ehProbeMaxS = LinkWatch.PROBE_STALL_S;

    /** Above {@link #provenRad}: the re-home's cap, so an early +200 deg stop is met no harder than the -200 deg one. */
    public static final double UNPROVEN_POWER = 0.2;
    /** {@code TurretZero.provenRad}. */
    public double provenRad = Double.POSITIVE_INFINITY;
    /** {@code TurretZero.unproven}: the re-home's cap both ways. */
    public boolean unproven;

    private static final String[] NAMES = {"Turret.KP", "Turret.KD", "Turret.KS", "Turret.KV_V_PER_DEG_S",
            "Turret.FREE_DEG_PER_S"};
    private final Tunables tunables = new Tunables(NAMES);
    private final KineticMechanismControl ctl;

    private Mode mode = Mode.OFF;
    private double goalDeg;
    private double aimRateDegPerS;
    private double yawRateDegPerS;
    private double powerCmd;
    private double lastCtl;
    private double lastFf;
    private double lastPower;
    private double angleDeg = Double.NaN;
    private double lastOffsetCounts = Double.NaN;
    private boolean lastZeroValid;
    private double speedDegPerS;
    private boolean ehLost;

    public static Turret create(KineticPort port) {
        return new Turret(port.mechanismControl("Turret", KineticMechanismControl.Type.TURRET));
    }

    public Turret(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Turret", KineticMechanismControl.Type.TURRET);
        // no motion profile: a trapezoid that stops at each goal would lag a moving one
        this.ctl.units("deg").ticksPerUnit(COUNTS_PER_DEG).softLimits(-TurretWrap.softLimit(), TurretWrap.softLimit())
                .maxPower(maxPower).tolerance(toleranceDeg).profile(0.0, 0.0);
        // the live port hands back a cached control: forget the last OpMode's state
        this.ctl.stop();
    }

    /** The QbTuning gains are per unit of power; Kinetic wants volts. */
    public static final double VOLTS_PER_POWER = 12.0;

    /** At a hold, kS acts outside this error (deg), so it does not chatter. */
    public static final double STATIC_DEADBAND_DEG = 0.25;
    /** Above this goal rate (deg/s), kS follows the rate's sign. */
    public static final double STATIC_RATE_DEG_PER_S = 2.0;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            kP = VOLTS_PER_POWER * tunables.get(0, kP / VOLTS_PER_POWER);
            kD = VOLTS_PER_POWER * tunables.get(1, kD / VOLTS_PER_POWER);
            kS = VOLTS_PER_POWER * tunables.get(2, kS / VOLTS_PER_POWER);
            kV = tunables.get(3, kV);
            freeDegPerS = Math.max(TOP_DEG_PER_S / 2.0, tunables.get(4, freeDegPerS));
        }
    }

    /**
     * Tracks a robot-relative angle (rad, any wrap).
     * @param aimRateRadPerS the bearing's rate in the field frame
     * @param yawRateRadPerS the chassis yaw rate
     */
    public void track(double wantedRad, double aimRateRadPerS, double yawRateRadPerS) {
        if (Double.isNaN(wantedRad) || Double.isInfinite(wantedRad)) {
            off();
            return;
        }
        double current = Double.isNaN(angleDeg) ? 0.0 : angleDeg;
        goalDeg = TurretWrap.choose(Math.toDegrees(wantedRad), current, TurretWrap.softLimit());
        aimRateDegPerS = finiteOr0(Math.toDegrees(aimRateRadPerS));
        yawRateDegPerS = finiteOr0(Math.toDegrees(yawRateRadPerS));
        mode = Mode.POSITION;
    }

    /** No feedforward. */
    public void hold(double angleRad) {
        track(angleRad, 0.0, 0.0);
    }

    /** Open loop for the re-home and the tuning program; still tapered when the zero is valid. */
    public void power(double p) {
        powerCmd = finiteOr0(p);
        mode = Mode.POWER;
    }

    public void off() {
        mode = Mode.OFF;
    }

    public void ehLost(boolean lost) {
        ehLost = lost;
    }

    /**
     * Step 11. Returns the power for both servos.
     * @param offsetCounts {@code TurretZero}'s offset
     * @param zeroValid false: no power, except open loop
     * @param dtS measured and uncapped
     */
    public double update(long rawCounts, double offsetCounts, double countsPerS, boolean zeroValid, double batteryV,
                         double dtS) {
        if (Double.compare(offsetCounts, lastOffsetCounts) != 0 || zeroValid != lastZeroValid) {
            // a new zero jumps the position, and Kinetic wants a stop() before that
            ctl.stop();
            lastOffsetCounts = offsetCounts;
            lastZeroValid = zeroValid;
        }
        double posCounts = rawCounts - offsetCounts;
        angleDeg = posCounts / COUNTS_PER_DEG;
        speedDegPerS = Double.isNaN(countsPerS) ? 0.0 : countsPerS / COUNTS_PER_DEG;
        ctl.maxPower(maxPower).tolerance(toleranceDeg);
        // kV and kS stay out of Kinetic: the feedforward below supplies both, with no double count
        ctl.gains().set(kP, kI, kD, 0.0, 0.0, kA, 0.0);
        double v = batteryV > 1.0 && !Double.isNaN(batteryV) ? batteryV : 12.0;
        double out;
        lastFf = 0.0;
        if (mode == Mode.POSITION && zeroValid) {
            ctl.goTo(goalDeg);
            lastCtl = ctl.update(posCounts, countsPerS, v, dtS);
            // kD times the goal's rate turns Kinetic's damping on the speed into damping on the error's rate
            double rate = aimRateDegPerS - yawRateDegPerS;
            double kff = Math.abs(kV) + Math.abs(kD);
            double err = goalDeg - angleDeg;
            double sign = Math.abs(rate) > STATIC_RATE_DEG_PER_S ? Math.signum(rate)
                    : (Math.abs(err) > STATIC_DEADBAND_DEG ? Math.signum(err) : 0.0);
            double ffMax = Math.min(maxPower, (kff * TOP_DEG_PER_S * (sotmMaxTurretRateFrac + 0.1) + Math.abs(kS)) / v);
            lastFf = clamp((kff * rate + Math.abs(kS) * sign) / v, ffMax);
            out = clamp(lastCtl + lastFf, maxPower);
        } else if (mode == Mode.POWER) {
            ctl.power(powerCmd);
            lastCtl = ctl.update(posCounts, countsPerS, v, dtS);
            out = clamp(powerCmd, maxPower);
            if (!zeroValid) {
                // the angle is unknown: no soft limit or taper can be judged
                lastPower = out;
                return out;
            }
        } else {
            ctl.stop();
            lastCtl = ctl.update(posCounts, countsPerS, v, dtS);
            out = 0.0;
        }
        lastPower = taper(out, angleDeg, speedDegPerS, tWorstS());
        return lastPower;
    }

    /** The worst time (s) a command may run on. */
    public double tWorstS() {
        return loopWorstS + (ehLost ? ehProbeMaxS : 0.0);
    }

    /**
     * The largest speed (deg/s) toward one limit: run on, then brake, inside the soft limit. The first failed Expansion
     * Hub read stalls a loop before the hub is known lost: that one may use the margin, short of the hard stop.
     */
    public double speedLimitDegPerS(double angle, boolean towardHigh, double tWorst) {
        double soft = TurretWrap.softLimit();
        double dSoft = towardHigh ? soft - angle : angle + soft;
        double dHard = towardHigh ? HARD_STOP_DEG - angle : angle + HARD_STOP_DEG;
        double lim = Math.min(runOnLimit(dSoft, tWorst), runOnLimit(dHard - 2.0, loopWorstS + ehProbeMaxS));
        if (dSoft <= taperZoneDeg) {
            lim = Math.min(lim, taperMaxDegPerS);
        }
        return lim;
    }

    /** The largest speed that runs on for t, then brakes, within d. */
    private double runOnLimit(double d, double t) {
        double b = Math.abs(brakeDegPerS2);
        return b * (Math.sqrt(t * t + 2.0 * Math.max(0.0, d) / b) - t);
    }

    /** A command away from the limit is untouched. */
    public double taper(double power, double angle, double speedDegPerS, double tWorst) {
        if (Double.isNaN(angle) || power == 0.0) {
            return 0.0;
        }
        double soft = TurretWrap.softLimit();
        if ((power > 0.0 && angle >= soft) || (power < 0.0 && angle <= -soft)) {
            return 0.0;
        }
        boolean high = power > 0.0;
        double lim = speedLimitDegPerS(angle, high, tWorst);
        if (high) {
            lim = Math.min(lim, Math.max(UNPROVEN_POWER * freeDegPerS,
                    runOnLimit(Math.toDegrees(provenRad) - angle, tWorst)));
        }
        double toward = high ? speedDegPerS : -speedDegPerS;
        if (toward > lim) {
            return 0.0;
        }
        double cap = Math.min(maxPower, lim / freeDegPerS);
        if (unproven) {
            cap = Math.min(cap, UNPROVEN_POWER);
        }
        return clamp(power, cap);
    }

    /** The turret angle (deg) that points the shot at a field bearing. */
    public static double fieldLockDeg(double fieldBearingRad, double headingRad) {
        return TurretWrap.turretForBearing(Math.toDegrees(fieldBearingRad - headingRad));
    }

    private static double clamp(double v, double lim) {
        double l = Math.abs(lim);
        return v > l ? l : (v < -l ? -l : v);
    }

    private static double finiteOr0(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : v;
    }

    public Mode mode() {
        return mode;
    }

    public double goalDeg() {
        return goalDeg;
    }

    public double angleDeg() {
        return angleDeg;
    }

    public double lastPower() {
        return lastPower;
    }

    public double lastFeedforward() {
        return lastFf;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
