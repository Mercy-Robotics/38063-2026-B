package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The turret controller (KINETIC-PLAN.md 11.1 and 11.2; ARCHITECTURE.md 10.4 "Turret travel"; replaces the skeleton's
 * {@code TurretController}): a Kinetic {@code TURRET} control in degrees, <b>not</b> {@code continuous()}, with
 * {@code softLimits(-190, 190)}, every setpoint unwrapped by {@link TurretWrap} into that range first (so a target across
 * +/-180 deg never takes the short way into a hard stop or through the cable wrap), then the Queen Bee field-lock
 * feedforward added after {@code update}:
 * <pre>
 *   ffMax   = min(maxPower, kV * TOP * (SOTM_MAX_TURRET_RATE_FRAC + 0.1) / V)
 *   ffPower = clamp(kV * (-yaw rate + aim rate) / V, -ffMax, ffMax)      kV in V per deg/s
 *   power   = clamp(ctlPower + ffPower, -maxPower, maxPower)
 * </pre>
 * and the <b>{@code T_WORST} taper</b>: toward a soft limit the speed may be at most
 * {@code min(sqrt(2 brake d_soft), (d_hard - 2 deg) / T_WORST)}, and 90 deg/s inside 30 deg of a soft limit; a turret
 * already faster than that gets no power toward the limit, and none at or past the soft limit. {@code T_WORST} is 40 ms,
 * or 40 ms plus {@code EH_PROBE_MAX_MS} while EH_LOST (the CR servos hold their last command meanwhile, ARCHITECTURE.md
 * 7.2). The one power goes to <b>both</b> CR servos (decision A4: two signals, no Y cable; {@code TurretIOHardware}
 * writes it to each). Every gain is a {@code QbTuning.Turret} tunable read through the view [TUNE]; geometry is CAD
 * [VERIFY]. Allocation-free per loop apart from the Kinetic {@code update} allowance.
 */
public final class Turret {
    /** Through Bore counts per turret degree (CAD 8192 x 2.75 / 360) [VERIFY]. */
    public static final double COUNTS_PER_DEG = QbConfig.Turret.COUNTS_PER_DEG;
    /** The hard stops (deg) (CAD) [VERIFY]. */
    public static final double HARD_STOP_DEG = QbConfig.Turret.HARD_STOP_DEG;
    /** The soft limits (deg) (CAD; never closer than the soft margin to the hard stop). */
    public static final double SOFT_LIMIT_DEG = QbConfig.Turret.SOFT_LIMIT_DEG;
    /** The servo top speed (deg/s) [est, MEASURE]. */
    public static final double TOP_DEG_PER_S = QbConfig.Turret.SERVO_TOP_SPEED_DEG_PER_S;

    /** What the turret is asked for this loop. */
    public enum Mode { OFF, POSITION, POWER }

    // ------------------------------------------------------------------------------------------- tunables (Turret.*)
    public double kP = 0.02 * VOLTS_PER_POWER;
    public double kI = 0.0;
    public double kD = 0.0006 * VOLTS_PER_POWER;
    public double kS = 0.06 * VOLTS_PER_POWER;
    /** Volts per deg/s: the field-lock feedforward and the controller's kV [TUNE]. */
    public double kV = 0.0;
    public double kA = 0.0;
    public double maxPower = 1.0;
    public double toleranceDeg = 0.5;
    /** The braking deceleration of the taper (deg/s^2) [est, TUNE]. */
    public double brakeDegPerS2 = 1200.0;
    /** The taper zone next to a soft limit (deg) [TUNE]. */
    public double taperZoneDeg = 30.0;
    /** The speed cap inside the taper zone (deg/s) [TUNE]. */
    public double taperMaxDegPerS = 90.0;
    /** {@code SOTM_MAX_TURRET_RATE_FRAC} of the moving-shot ladder (SHOT-PHYSICS.md 10.3). */
    public double sotmMaxTurretRateFrac = 0.8;
    /** The worst loop (s) with the EH healthy (40 ms). */
    public double loopWorstS = 0.040;
    /** {@code EH_PROBE_MAX_MS} in seconds (FieldLab FL-01) [VERIFY; 25 ms est]. */
    public double ehProbeMaxS = QbTuning.Io.EH_PROBE_MAX_MS / 1000.0;

    private int[] slots;
    private final KineticMechanismControl ctl;

    private Mode mode = Mode.OFF;
    private double goalDeg;
    private double aimRateDegPerS;
    private double yawRateDegPerS;
    private double powerCmd;
    private double lastPower;
    private double lastCtl;
    private double lastFf;
    private double angleDeg = Double.NaN;
    private double lastOffsetCounts = Double.NaN;
    private boolean lastZeroValid;
    private double speedDegPerS;
    private boolean ehLost;

    /** A turret on its own control ({@code KineticPort.mechanismControl("Turret", TURRET)} in the robot). */
    /** The robot's {@code Turret}: its control from {@code KineticPort.mechanismControl("Turret", TURRET)}. */
    public static Turret create(KineticPort port) {
        return new Turret(port.mechanismControl("Turret", KineticMechanismControl.Type.TURRET));
    }

    public Turret(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Turret", KineticMechanismControl.Type.TURRET);
        // No motion profile: the goal moves every loop while tracking, and a trapezoid that stops at each goal would
        // lag a moving one; the CR servos' top speed limits a slew.
        this.ctl.units("deg").ticksPerUnit(COUNTS_PER_DEG).softLimits(-TurretWrap.softLimit(), TurretWrap.softLimit())
                .maxPower(maxPower).tolerance(toleranceDeg).profile(0.0, 0.0);
        // the live port hands back Kinetic's cached control: forget the last OpMode's position and integral (M5 review)
        this.ctl.stop();
    }

    /**
     * The bound tunables. The skeleton gains ({@code Turret.KP}, {@code KD}, {@code KS}) are in power units; Kinetic's
     * control wants volts, so they are scaled by the 12 V nominal ({@link #VOLTS_PER_POWER}). {@code Turret.KV_V_PER_DEG_S}
     * (the field-lock feedforward) is a CORE handoff until it lands in {@code QbTuning} (an unbound name keeps the start
     * value).
     */
    private static final String[] NAMES = {
            "Turret.KP", "Turret.KD", "Turret.KS", "Turret.MAX_POWER", "Turret.TAPER_ZONE_DEG",
            "Turret.TAPER_MAX_DEG_PER_SEC", "Shot.SOTM_MAX_TURRET_RATE_FRAC", "Turret.KV_V_PER_DEG_S"};

    /** Volts per unit of power: the skeleton's power-unit gains times this are Kinetic's volt gains. */
    public static final double VOLTS_PER_POWER = 12.0;

    /** At a hold, kS acts outside this error band (deg), so it does not chatter at the goal. */
    public static final double STATIC_DEADBAND_DEG = 0.25;
    /** While tracking faster than this (deg/s), kS follows the goal's rate. */
    public static final double STATIC_RATE_DEG_PER_S = 2.0;

    /** Looks the tunable slots up once (setup). A missing tunable keeps its start value. */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables into this controller (each loop; allocation-free). */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        kP = VOLTS_PER_POWER * Superstructure.read(v, slots[0], kP / VOLTS_PER_POWER);
        kD = VOLTS_PER_POWER * Superstructure.read(v, slots[1], kD / VOLTS_PER_POWER);
        kS = VOLTS_PER_POWER * Superstructure.read(v, slots[2], kS / VOLTS_PER_POWER);
        maxPower = Math.min(1.0, Math.abs(Superstructure.read(v, slots[3], maxPower)));
        taperZoneDeg = Superstructure.read(v, slots[4], taperZoneDeg);
        taperMaxDegPerS = Superstructure.read(v, slots[5], taperMaxDegPerS);
        sotmMaxTurretRateFrac = Superstructure.read(v, slots[6], sotmMaxTurretRateFrac);
        kV = Superstructure.read(v, slots[7], kV);
    }

    // ------------------------------------------------------------------------------------------- per loop asks

    /**
     * Track a robot-relative turret angle (rad, any wrap) with the field-lock feedforward.
     *
     * @param wantedRad      the wanted turret angle (rad); unwrapped by {@link TurretWrap} near the current angle
     * @param aimRateRadPerS the solver's turret rate (rad/s) in the field frame (0 for a fixed bearing)
     * @param yawRateRadPerS the chassis yaw rate (rad/s)
     */
    public void track(double wantedRad, double aimRateRadPerS, double yawRateRadPerS) {
        if (Double.isNaN(wantedRad) || Double.isInfinite(wantedRad)) {
            off();
            return;
        }
        double current = Double.isNaN(angleDeg) ? 0.0 : angleDeg;
        goalDeg = chooseDeg(Math.toDegrees(wantedRad), current, TurretWrap.softLimit());
        aimRateDegPerS = finiteOr0(Math.toDegrees(aimRateRadPerS));
        yawRateDegPerS = finiteOr0(Math.toDegrees(yawRateRadPerS));
        mode = Mode.POSITION;
    }

    /** Hold a turret angle (rad, already inside the travel; clamped to the soft limits), no feedforward. */
    public void hold(double angleRad) {
        track(angleRad, 0.0, 0.0);
        aimRateDegPerS = 0.0;
        yawRateDegPerS = 0.0;
    }

    /** Open loop (the re-home's clamped seek, the tuning program's steps); still cut at the soft limits and tapered. */
    public void power(double p) {
        powerCmd = finiteOr0(p);
        mode = Mode.POWER;
    }

    /** No power this loop. */
    public void off() {
        mode = Mode.OFF;
    }

    /** EH_LOST stretches {@code T_WORST} by the probe cap. */
    public void ehLost(boolean lost) {
        ehLost = lost;
    }

    /**
     * Step 11: the controller with the measured, uncapped {@code dt} (KINETIC-PLAN.md 11.1), then the feedforward and
     * the taper. Returns the power for both servos.
     *
     * @param rawCounts     the raw Through Bore count
     * @param offsetCounts  {@code TurretZero}'s offset (angle = (raw - offset) / counts per degree)
     * @param countsPerS    the raw count rate
     * @param zeroValid     false: no turret power at all (ARCHITECTURE.md 10.4), except an open-loop re-home seek
     * @param batteryV      the battery voltage
     * @param dtS           the measured loop {@code dt}, uncapped
     */
    public double update(long rawCounts, double offsetCounts, double countsPerS, boolean zeroValid, double batteryV,
                         double dtS) {
        if (Double.compare(offsetCounts, lastOffsetCounts) != 0 || zeroValid != lastZeroValid) {
            // a new zero (the INIT confirm, a re-home) jumps the position: Kinetic asks for stop() before a re-zero so
            // its velocity unwrap never reads the jump as motion (M5 review m1)
            ctl.stop();
            lastOffsetCounts = offsetCounts;
            lastZeroValid = zeroValid;
        }
        double posCounts = rawCounts - offsetCounts;
        angleDeg = posCounts / COUNTS_PER_DEG;
        speedDegPerS = Double.isNaN(countsPerS) ? 0.0 : countsPerS / COUNTS_PER_DEG;
        ctl.maxPower(maxPower).tolerance(toleranceDeg);
        // Kinetic gets no kV: the field-lock feedforward below is the only velocity feedforward (no double count)
        // and no kS: the static term below follows the goal's rate while tracking and the error's sign at a hold
        ctl.gains().set(kP, kI, kD, 0.0, 0.0, kA, 0.0);
        double v = batteryV > 1.0 && !Double.isNaN(batteryV) ? batteryV : 12.0;
        double out;
        lastFf = 0.0;
        if (mode == Mode.POSITION && zeroValid) {
            ctl.goTo(goalDeg);
            lastCtl = ctl.update(posCounts, countsPerS, v, dtS);
            // The field-lock feedforward: the goal's rate (the bearing rate minus the yaw rate). kV drives it, and kD
            // times it turns Kinetic's damping on the measured speed into damping on the error's rate. Its clamp is
            // tied to SOTM_MAX_TURRET_RATE_FRAC plus 0.1 (KINETIC-PLAN.md 11.2).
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
                // The re-home's seek: the angle is unknown, so no soft limit or taper can be judged here.
                lastPower = out;
                return out;
            }
        } else {
            ctl.stop();
            lastCtl = ctl.update(posCounts, countsPerS, v, dtS);
            out = 0.0;
        }
        out = taper(out, angleDeg, speedDegPerS, tWorstS());
        lastPower = out;
        return out;
    }

    /**
     * {@link TurretWrap#choose}'s angle without its result object (step 9 allocates nothing): the equivalent of
     * {@code wantedDeg} inside +/-{@code limitDeg} nearest {@code currentDeg}, or the nearer limit when none fits.
     */
    public static double chooseDeg(double wantedDeg, double currentDeg, double limitDeg) {
        double limit = Math.min(Math.abs(limitDeg), TurretWrap.softLimit());
        double base = TurretWrap.wrap180(wantedDeg);
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = base + 360.0 * k;
            if (c < -limit || c > limit) {
                continue;
            }
            if (Double.isNaN(best) || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) {
                best = c;
            }
        }
        return Double.isNaN(best) ? Math.max(-limit, Math.min(limit, base)) : best;
    }

    /** {@code T_WORST}: 40 ms, or 40 ms plus {@code EH_PROBE_MAX_MS} while EH_LOST. */
    public double tWorstS() {
        return loopWorstS + (ehLost ? ehProbeMaxS : 0.0);
    }

    /**
     * The speed limit toward the nearer limit (deg/s) at {@code angle}: the braking limit, the {@code T_WORST} limit,
     * and the taper-zone cap, the smallest wins.
     */
    public double speedLimitDegPerS(double angle, boolean towardHigh, double tWorst) {
        double soft = TurretWrap.softLimit();
        double dSoft = towardHigh ? soft - angle : angle + soft;
        double dHard = towardHigh ? HARD_STOP_DEG - angle : angle + HARD_STOP_DEG;
        double brake = Math.sqrt(2.0 * Math.abs(brakeDegPerS2) * Math.max(0.0, dSoft));
        double worst = Math.max(0.0, dHard - 2.0) / Math.max(1e-3, tWorst);
        double lim = Math.min(brake, worst);
        if (dSoft <= taperZoneDeg) {
            lim = Math.min(lim, taperMaxDegPerS);
        }
        return lim;
    }

    /** The taper and the soft-limit cut on one power command (commands away from the limit are untouched). */
    public double taper(double power, double angle, double speedDegPerS, double tWorst) {
        if (Double.isNaN(angle)) {
            return 0.0;
        }
        double soft = TurretWrap.softLimit();
        if ((power > 0.0 && angle >= soft) || (power < 0.0 && angle <= -soft)) {
            return 0.0;
        }
        if (power == 0.0) {
            return 0.0;
        }
        boolean high = power > 0.0;
        double lim = speedLimitDegPerS(angle, high, tWorst);
        double toward = high ? speedDegPerS : -speedDegPerS;
        if (toward > lim) {
            return 0.0;
        }
        double cap = Math.min(maxPower, lim / TOP_DEG_PER_S);
        return clamp(power, cap);
    }

    /** The field-locked turret angle (deg, wrapped) for a field bearing and the chassis heading (both rad). */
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

    /** The unwrapped goal (deg) of the last {@link #track}. */
    public double goalDeg() {
        return goalDeg;
    }

    /** The angle (deg) of the last update. */
    public double angleDeg() {
        return angleDeg;
    }

    public double lastPower() {
        return lastPower;
    }

    /** The field-lock feedforward of the last update ({@code Turret/FieldLockFF}). */
    public double lastFeedforward() {
        return lastFf;
    }

    public boolean atTarget() {
        return mode == Mode.POSITION && ctl.atTarget();
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
