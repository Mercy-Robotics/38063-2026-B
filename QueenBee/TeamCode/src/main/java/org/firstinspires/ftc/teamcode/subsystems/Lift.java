package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticGains;
import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The lift controller (KINETIC-PLAN.md 11.1; ARCHITECTURE.md 7.2 "Limits sized for the worst loop"): a Kinetic
 * {@code LIFT} control in inches (the design's unit for the app pages; this class's API is SI), a trapezoid profile, and
 * STATIC gravity ({@code KineticGains.Gravity.STATIC}), soft limits off both stops (the CG2 default, 2 to 148 mm, from
 * {@code QbConfig.Lift}). On top of the control:
 * <ul>
 *   <li><b>the end-of-travel power limit</b>: within {@link #endZoneM} of either end the power toward that end is capped
 *       so that {@code speed x (T_WORST + the EH watchdog)} stays under the remaining travel minus 2 mm (the lift is on
 *       the EH, so while EH_LOST it holds its last power until the hub's watchdog trips);</li>
 *   <li>{@link #power} for the re-zero stall on the bottom stop (no soft limit below while the zero is unknown).</li>
 * </ul>
 * The zero is an offset in counts ({@code LiftMachine} owns it; the encoder is never written). Every gain is a
 * {@code QbTuning.Lift} tunable [TUNE]; the geometry is CAD [VERIFY]. Allocation-free apart from the Kinetic
 * {@code update} allowance.
 */
public final class Lift {
    /** Encoder counts per meter (CAD) [VERIFY]. */
    public static final double COUNTS_PER_M = QbConfig.Lift.COUNTS_PER_M;
    /** Counts per inch (the control's unit). */
    public static final double COUNTS_PER_INCH = COUNTS_PER_M * 0.0254;
    /** Soft limits (m) (CAD, the CG2 default) [VERIFY]. */
    public static final double SOFT_LOW_M = QbConfig.Lift.SOFT_LOW_M;
    public static final double SOFT_HIGH_M = QbConfig.Lift.SOFT_HIGH_M;
    /** The hard stops (m): 0 and the travel. */
    public static final double TRAVEL_M = QbConfig.Lift.TRAVEL_M;
    /** The lift's free speed at full power (m/s) (CAD) [VERIFY]. */
    public static final double FREE_SPEED_MPS = QbConfig.Lift.FREE_SPEED_MPS;

    /** What the lift is asked for this loop. */
    public enum Mode { OFF, POSITION, POWER }

    // ------------------------------------------------------------------------------------------- tunables (Lift.*)
    public double kP = 0.02 * 12.0 * 25.4;
    public double kI = 0.0;
    public double kD = 0.0;
    public double kS = 0.0;
    public double kV = 0.0;
    public double kA = 0.0;
    /** STATIC gravity (V) [TUNE]. */
    public double kG = 0.04 * 12.0;
    public double maxPower = 0.9;
    /** Profile (m/s and m/s^2) [est: 10 in/s, 40 in/s^2]. */
    public double profileVelMps = 0.254;
    public double profileAccMps2 = 1.016;
    /** AtTarget band (m) [TUNE]. */
    public double toleranceM = 0.00127;
    /** The end-of-travel zone (m) [TUNE]. */
    public double endZoneM = 0.020;
    /** The hub's comms watchdog time (s) [VERIFY]. */
    public double ehWatchdogS = 0.1;
    /** {@code T_WORST}'s loop part (s). */
    public double loopWorstS = 0.040;
    /** {@code EH_PROBE_MAX_MS} (s) [VERIFY]. */
    public double ehProbeMaxS = QbTuning.Io.EH_PROBE_MAX_MS / 1000.0;
    /** Travel kept in reserve by the end cap (m) ({@code Lift.END_CAP_MARGIN_M}). */
    public double endMarginM = 0.002;

    private int[] slots;
    private final KineticMechanismControl ctl;
    private Mode mode = Mode.OFF;
    private double goalM;
    private double powerCmd;
    private double positionM = Double.NaN;
    private double speedMps;
    private boolean ehLost;
    private double lastPower;
    private boolean lastZeroValid;
    private long lastZeroCounts;

    /** The robot's {@code Lift}: its control from {@code KineticPort.mechanismControl("Lift", LIFT)}. */
    public static Lift create(KineticPort port) {
        return new Lift(port.mechanismControl("Lift", KineticMechanismControl.Type.LIFT));
    }

    public Lift(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Lift", KineticMechanismControl.Type.LIFT);
        this.ctl.units("in").ticksPerUnit(COUNTS_PER_INCH).softLimits(SOFT_LOW_M / 0.0254, SOFT_HIGH_M / 0.0254)
                .maxPower(maxPower).tolerance(toleranceM / 0.0254).profile(profileVelMps / 0.0254, profileAccMps2 / 0.0254);
        this.ctl.gains().gravity(KineticGains.Gravity.STATIC);
        // the live port hands back Kinetic's cached control: forget the last OpMode's position and integral (M5 review)
        this.ctl.stop();
    }

    /**
     * The bound tunables. {@code Lift.KP_PER_MM} and {@code Lift.KG} are the skeleton's power-unit gains, scaled to
     * Kinetic's volts per inch and volts here; {@code Lift.KS_V}, {@code KV_V_PER_MPS}, and {@code KA_V_PER_MPS2} (SI) are
     * scaled to Kinetic's inch units here (an unbound name keeps the start value).
     */
    private static final String[] NAMES = {
            "Lift.KP_PER_MM", "Lift.KG", "Lift.MAX_POWER", "Lift.PROFILE_MAX_MPS", "Lift.PROFILE_ACCEL_MPS2",
            "Lift.TOLERANCE_MM", "Lift.END_CAP_ZONE_M", "Lift.END_CAP_MARGIN_M", "Lift.EH_WATCHDOG_S", "Lift.KS_V",
            "Lift.KV_V_PER_MPS", "Lift.KA_V_PER_MPS2"};

    /** Volts per unit of power (12 V nominal). */
    public static final double VOLTS_PER_POWER = 12.0;

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        kP = VOLTS_PER_POWER * 25.4 * Superstructure.read(v, slots[0], kP / (VOLTS_PER_POWER * 25.4));
        kG = VOLTS_PER_POWER * Superstructure.read(v, slots[1], kG / VOLTS_PER_POWER);
        maxPower = Math.min(1.0, Math.abs(Superstructure.read(v, slots[2], maxPower)));
        profileVelMps = Superstructure.read(v, slots[3], profileVelMps);
        profileAccMps2 = Superstructure.read(v, slots[4], profileAccMps2);
        toleranceM = Superstructure.read(v, slots[5], toleranceM * 1000.0) / 1000.0;
        endZoneM = Superstructure.read(v, slots[6], endZoneM);
        endMarginM = Superstructure.read(v, slots[7], endMarginM);
        ehWatchdogS = Superstructure.read(v, slots[8], ehWatchdogS);
        kS = Superstructure.read(v, slots[9], kS);
        kV = 0.0254 * Superstructure.read(v, slots[10], kV / 0.0254); // V per m/s to Kinetic's V per in/s
        kA = 0.0254 * Superstructure.read(v, slots[11], kA / 0.0254);
    }

    /** Go to a height (m), clamped to the soft limits. */
    public void goTo(double heightM) {
        if (Double.isNaN(heightM) || Double.isInfinite(heightM)) {
            off();
            return;
        }
        goalM = Math.max(SOFT_LOW_M, Math.min(SOFT_HIGH_M, heightM));
        mode = Mode.POSITION;
    }

    /** Open loop (the re-zero stall on the bottom stop). */
    public void power(double p) {
        powerCmd = Double.isNaN(p) ? 0.0 : p;
        mode = Mode.POWER;
    }

    public void off() {
        mode = Mode.OFF;
    }

    public void ehLost(boolean lost) {
        ehLost = lost;
    }

    /**
     * Step 11: the control with the measured, uncapped {@code dt}, then the end-of-travel cap.
     *
     * @param rawCounts  the lift encoder
     * @param zeroCounts the counts at the bottom stop ({@code LiftMachine}); ignored when {@code zeroValid} is false
     * @param zeroValid  false: only {@link Mode#POWER} drives (the re-zero), position moves send 0
     */
    public double update(long rawCounts, long zeroCounts, double countsPerS, boolean zeroValid, double batteryV,
                         double dtS) {
        if (zeroValid != lastZeroValid || (zeroValid && zeroCounts != lastZeroCounts)) {
            // a new zero jumps the position: stop() first, as Kinetic asks before a re-zero (M5 review m1)
            ctl.stop();
            lastZeroValid = zeroValid;
            lastZeroCounts = zeroCounts;
        }
        ctl.maxPower(maxPower).tolerance(toleranceM / 0.0254).profile(profileVelMps / 0.0254, profileAccMps2 / 0.0254);
        ctl.gains().set(kP, kI, kD, kS, kV, kA, kG);
        double pos = zeroValid ? rawCounts - zeroCounts : Double.NaN;
        positionM = zeroValid ? pos / COUNTS_PER_M : Double.NaN;
        speedMps = Double.isNaN(countsPerS) ? 0.0 : countsPerS / COUNTS_PER_M;
        double v = batteryV > 1.0 && !Double.isNaN(batteryV) ? batteryV : 12.0;
        double out;
        if (mode == Mode.POSITION && zeroValid) {
            ctl.goTo(goalM / 0.0254);
            out = ctl.update(pos, countsPerS, v, dtS);
        } else if (mode == Mode.POWER) {
            ctl.power(powerCmd);
            // the zero may be unknown: feed the raw count (no soft limit is judged on it)
            out = Math.max(-maxPower, Math.min(maxPower, powerCmd));
            ctl.update(zeroValid ? pos : rawCounts, countsPerS, v, dtS);
            if (zeroValid) {
                out = endCap(out, positionM);
            }
            lastPower = out;
            return out;
        } else {
            ctl.stop();
            ctl.update(zeroValid ? pos : rawCounts, countsPerS, v, dtS);
            out = 0.0;
        }
        out = endCap(out, positionM);
        lastPower = out;
        return out;
    }

    /** {@code T_WORST} plus the EH watchdog: how long a last power may run on. */
    public double runOnS() {
        return loopWorstS + (ehLost ? ehProbeMaxS : 0.0) + ehWatchdogS;
    }

    /**
     * The end-of-travel cap: within {@link #endZoneM} of an end, the power toward it is capped so the free-speed run-on
     * over {@link #runOnS} stays under the remaining travel minus 2 mm. NaN position: 0 (fails closed).
     */
    public double endCap(double power, double heightM) {
        if (Double.isNaN(heightM)) {
            return 0.0;
        }
        if (power == 0.0) {
            return 0.0;
        }
        double remaining = power > 0.0 ? TRAVEL_M - heightM : heightM;
        if (remaining > endZoneM) {
            return power;
        }
        double room = Math.max(0.0, remaining - endMarginM);
        double cap = room / (runOnS() * Math.max(1e-6, FREE_SPEED_MPS));
        cap = Math.min(cap, maxPower);
        return Math.max(-cap, Math.min(cap, power));
    }

    public Mode mode() {
        return mode;
    }

    public double goalM() {
        return goalM;
    }

    /** Height (m) of the last update; NaN with no zero. */
    public double positionM() {
        return positionM;
    }

    public double speedMps() {
        return speedMps;
    }

    public double lastPower() {
        return lastPower;
    }

    public boolean atTarget() {
        return mode == Mode.POSITION && ctl.atTarget();
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
