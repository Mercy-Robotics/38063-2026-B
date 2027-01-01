package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LinkWatch;
import com.kinetic.KineticGains;
import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The lift controller: a Kinetic LIFT control in inches with a trapezoid profile and static gravity; this class's API
 * is SI. Near either end the power toward it is capped so that the lift stops short even if the last power runs on
 * through a slow loop and the Expansion Hub's watchdog. {@code LiftMachine} owns the zero.
 */
public final class Lift {
    public static final double COUNTS_PER_M = QbConfig.Lift.COUNTS_PER_M;
    /** The control works in inches. */
    public static final double COUNTS_PER_INCH = COUNTS_PER_M * 0.0254;
    public static final double SOFT_LOW_M = QbConfig.Lift.SOFT_LOW_M;
    public static final double SOFT_HIGH_M = QbConfig.Lift.SOFT_HIGH_M;
    public static final double TRAVEL_M = QbConfig.Lift.TRAVEL_M;
    public static final double FREE_SPEED_MPS = QbConfig.Lift.FREE_SPEED_MPS;

    public enum Mode { OFF, POSITION, POWER }

    public double kP = 0.02 * 12.0 * 25.4;
    public double kI = 0.0;
    public double kD = 0.0;
    public double kS = 0.0;
    /** V per in/s: without it the lift trails its profile and peaks near 60% of the motor's speed. */
    public double kV = 0.9 * 12.0 * 0.0254 / FREE_SPEED_MPS;
    /** V per in/s^2: the 3.4 kg carriage [est] on the 80 mm/turn pulley, 1.834 N m at 12 V. MEASURE */
    public double kA = 0.0072;
    /** V */
    public double kG = 0.04 * 12.0;
    public double maxPower = 1.0;
    /** m/s */
    public double profileVelMps = 0.254;
    public double profileAccMps2 = Double.parseDouble(System.getProperty("liftA", "6.0"));
    /** m */
    public double toleranceM = 0.004;
    /** The end cap works within this of an end (m). */
    public double endZoneM = 0.020;
    /** The hub's comms watchdog (s). VERIFY */
    public double ehWatchdogS = 2.5;
    /** The longest loop (s). */
    public double loopWorstS = 0.040;
    public double ehProbeMaxS = LinkWatch.PROBE_STALL_S;
    /** Travel the end cap keeps in reserve (m). */
    public double endMarginM = 0.002;

    private static final String[] NAMES = {"Lift.KP_PER_MM", "Lift.KG", "Lift.PROFILE_MAX_MPS"};
    private final Tunables tunables = new Tunables(NAMES);
    private final KineticMechanismControl ctl;
    private Mode mode = Mode.OFF;
    private double goalM;
    private double powerCmd;
    private double positionM = Double.NaN;
    private double speedMps;
    private boolean ehLost;
    private boolean lastZeroValid;
    private long lastZeroCounts;

    public static Lift create(KineticPort port) {
        return new Lift(port.mechanismControl("Lift", KineticMechanismControl.Type.LIFT));
    }

    public Lift(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Lift", KineticMechanismControl.Type.LIFT);
        this.ctl.units("in").ticksPerUnit(COUNTS_PER_INCH).softLimits(SOFT_LOW_M / 0.0254, SOFT_HIGH_M / 0.0254)
                .maxPower(maxPower).tolerance(toleranceM / 0.0254)
                .profile(profileVelMps / 0.0254, profileAccMps2 / 0.0254);
        this.ctl.gains().gravity(KineticGains.Gravity.STATIC);
        // the live port hands back a cached control: forget the last OpMode's state
        this.ctl.stop();
    }

    /** The QbTuning gains are per unit of power; Kinetic wants volts. */
    public static final double VOLTS_PER_POWER = 12.0;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            kP = VOLTS_PER_POWER * 25.4 * tunables.get(0, kP / (VOLTS_PER_POWER * 25.4));
            kG = VOLTS_PER_POWER * tunables.get(1, kG / VOLTS_PER_POWER);
            profileVelMps = tunables.get(2, profileVelMps);
        }
    }

    public void goTo(double heightM) {
        if (Double.isNaN(heightM) || Double.isInfinite(heightM)) {
            off();
            return;
        }
        goalM = Math.max(SOFT_LOW_M, Math.min(SOFT_HIGH_M, heightM));
        mode = Mode.POSITION;
    }

    /** Open loop, for the re-zero on the bottom stop. */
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
     * Step 11.
     * @param zeroCounts the counts at the bottom stop
     * @param zeroValid false: only {@link Mode#POWER} drives
     */
    public double update(long rawCounts, long zeroCounts, double countsPerS, boolean zeroValid, double batteryV,
                         double dtS) {
        if (zeroValid != lastZeroValid || (zeroValid && zeroCounts != lastZeroCounts)) {
            // a new zero jumps the position, and Kinetic wants a stop() before that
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
            return out;
        } else {
            ctl.stop();
            ctl.update(zeroValid ? pos : rawCounts, countsPerS, v, dtS);
            out = 0.0;
        }
        return endCap(out, positionM);
    }

    /** How long a last power may run on (s). */
    public double runOnS() {
        return loopWorstS + (ehLost ? ehProbeMaxS : 0.0) + ehWatchdogS;
    }

    /** Caps the power toward a near end by the free-speed travel over {@link #runOnS}. A NaN height gives 0. */
    public double endCap(double power, double heightM) {
        if (Double.isNaN(heightM) || power == 0.0) {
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

    public double goalM() {
        return goalM;
    }

    /** m; NaN with no zero. */
    public double positionM() {
        return positionM;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
