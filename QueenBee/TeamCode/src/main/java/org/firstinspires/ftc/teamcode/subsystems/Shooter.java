package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The shooter (KINETIC-PLAN.md 11.1; SHOT-PHYSICS.md 5; M5-PLAN.md G10): the flywheel motor through a Kinetic
 * {@code FLYWHEEL} control in main-shaft rad/s, fed the <b>windowed</b> speed from {@link FlywheelSpeed} (the hub's
 * 28-count velocity is too coarse), with the at-speed band from {@code QbTuning.Shooter.READY_BAND_*}; and the hood
 * Axon:
 * <ul>
 *   <li><b>command</b>: hood angle (rad) to servo position through the two-point map {@link #servoAtLowStop} and
 *       {@link #servoAtHighStop} [MEASURE: the servo range check], clamped to the hood soft limits (the stow on the high
 *       stop is the one exception, {@link #stowHood});</li>
 *   <li><b>feedback</b>: the analog volts to hood angle through the two-point map {@code Hood.FB_V_AT_MIN} and
 *       {@code FB_V_AT_MAX} [MEASURE]. <b>Invalid until both are set</b> (positive and different) and the reading is
 *       finite and inside the map (plus a margin), so AUTO_SCORE and AIM_ASSIST refuse and the presets run on the
 *       command (G10).</li>
 * </ul>
 * Allocation-free apart from the Kinetic {@code update} allowance.
 */
public final class Shooter {
    /** Main-shaft counts per radian (the motor's 28 counts through the 16:24 belt) (CAD) [VERIFY]. */
    public static final double MAIN_COUNTS_PER_RAD = QbConfig.Shooter.MAIN_COUNTS_PER_REV / (2.0 * Math.PI);
    public static final double HOOD_LOW_RAD = QbConfig.Hood.STOP_LOW_RAD;
    public static final double HOOD_HIGH_RAD = QbConfig.Hood.STOP_HIGH_RAD;
    public static final double HOOD_SOFT_LOW_RAD = QbConfig.Hood.SOFT_LOW_RAD;
    public static final double HOOD_SOFT_HIGH_RAD = QbConfig.Hood.SOFT_HIGH_RAD;

    // ------------------------------------------------------------------------------------------- tunables
    public double kP = 0.0;
    public double kI = 0.0;
    public double kS = 0.0;
    /** Volts per main-shaft rad/s [TUNE]. */
    public double kV = 12.0 / (QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO);
    public double kA = 0.0;
    /** Bang-bang below the reference (Kinetic {@code bangBang}) [TUNE]. */
    public boolean bangBang = false;
    public double bangFeedforwardScale = 1.0;
    /** The at-speed band below and above the target (fractions; {@code QbTuning.Shooter.READY_BAND_*}). */
    public double readyBandPollen = 0.02;
    public double readyBandNectar = 0.03;
    /** The speed window (s) [TUNE]. */
    public double speedWindowS = 0.1;
    /** Hood feedback volts at the low and high stop [MEASURE]; 0 or NaN = not set (invalid). */
    public double fbVAtMin = 0.0;
    public double fbVAtMax = 0.0;
    /** The smallest span between the two map volts that counts as set ({@code Hood.FB_MIN_SPAN_V}). */
    public double fbMinSpanV = 0.3;
    /** Hood servo positions at the low and high stop [MEASURE: the servo range check]. */
    public double servoAtLowStop = 0.30;
    public double servoAtHighStop = 0.30 + QbConfig.Hood.RATIO * (HOOD_HIGH_RAD - HOOD_LOW_RAD) / Math.toRadians(355.0);
    /** Feedback outside the map by more than this (rad) is invalid. */
    public double fbMarginRad = Math.toRadians(3.0);

    private int[] slots;
    private final KineticMechanismControl ctl;
    private final FlywheelSpeed speed;
    private double targetRadPerS;
    private boolean nectar;
    private double hoodCmdRad = Double.NaN;
    private boolean hoodStow;
    private boolean feedbackValid;
    private double hoodRad = Double.NaN;
    private double lastHoodRad = Double.NaN;
    private double hoodRateRadPerS;
    private double wheelRadPerS;

    /** The robot's {@code Shooter}: its control from {@code KineticPort.mechanismControl("Flywheel", FLYWHEEL)}. */
    public static Shooter create(KineticPort port) {
        return new Shooter(port.mechanismControl("Flywheel", KineticMechanismControl.Type.FLYWHEEL));
    }

    public Shooter(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Flywheel", KineticMechanismControl.Type.FLYWHEEL);
        this.ctl.units("rad").ticksPerUnit(MAIN_COUNTS_PER_RAD).maxPower(1.0);
        // the live port hands back Kinetic's cached control: forget the last OpMode's state (M5 review m1)
        this.ctl.stop();
        this.speed = new FlywheelSpeed(QbConfig.Shooter.MAIN_COUNTS_PER_REV, speedWindowS);
    }

    /**
     * The bound tunables: the ready bands and the hood two-point map are in {@code QbTuning}; the flywheel gains, the
     * bang-bang switch, and the hood servo map are a CORE handoff ({@code docs/m5/handoffs-m5-super.md}) and keep their
     * start values until then.
     */
    private static final String[] NAMES = {
            "Shooter.READY_BAND_POLLEN", "Shooter.READY_BAND_NECTAR", "Hood.FB_V_AT_MIN", "Hood.FB_V_AT_MAX",
            "Hood.FB_MIN_SPAN_V", "Shooter.KP", "Shooter.KI", "Shooter.KS", "Shooter.KV", "Shooter.KA",
            "Shooter.BANG_BANG", "Shooter.BANG_FF_SCALE", "Hood.SERVO_AT_LOW_STOP", "Hood.SERVO_AT_HIGH_STOP"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        readyBandPollen = Superstructure.read(v, slots[0], readyBandPollen);
        readyBandNectar = Superstructure.read(v, slots[1], readyBandNectar);
        fbVAtMin = Superstructure.read(v, slots[2], fbVAtMin);
        fbVAtMax = Superstructure.read(v, slots[3], fbVAtMax);
        fbMinSpanV = Superstructure.read(v, slots[4], fbMinSpanV);
        kP = Superstructure.read(v, slots[5], kP);
        kI = Superstructure.read(v, slots[6], kI);
        kS = Superstructure.read(v, slots[7], kS);
        kV = Superstructure.read(v, slots[8], kV);
        kA = Superstructure.read(v, slots[9], kA);
        bangBang = Superstructure.readBool(v, slots[10], bangBang);
        bangFeedforwardScale = Superstructure.read(v, slots[11], bangFeedforwardScale);
        servoAtLowStop = Superstructure.read(v, slots[12], servoAtLowStop);
        servoAtHighStop = Superstructure.read(v, slots[13], servoAtHighStop);
    }

    /** Spin the main shaft to this speed (rad/s); 0 or NaN = coast. */
    public void spin(double mainRadPerS, boolean nectarBand) {
        targetRadPerS = Double.isNaN(mainRadPerS) || Double.isInfinite(mainRadPerS) ? 0.0 : Math.max(0.0, mainRadPerS);
        nectar = nectarBand;
    }

    /** Aim the hood (rad), clamped to the soft limits; NaN = no hood command this loop. */
    public void hood(double rad) {
        hoodStow = false;
        hoodCmdRad = Double.isNaN(rad) || Double.isInfinite(rad) ? Double.NaN
                : Math.max(HOOD_SOFT_LOW_RAD, Math.min(HOOD_SOFT_HIGH_RAD, rad));
    }

    /** The stow: the hood on its high stop (R103; the lob's pose too). */
    public void stowHood() {
        hoodStow = true;
        hoodCmdRad = HOOD_HIGH_RAD;
    }

    /** The servo position for a hood angle through the two-point command map. */
    public double servoFor(double rad) {
        return servoAtLowStop + (rad - HOOD_LOW_RAD) * (servoAtHighStop - servoAtLowStop) / (HOOD_HIGH_RAD - HOOD_LOW_RAD);
    }

    /** The feedback map is set: both points positive and different. */
    public boolean feedbackMapSet() {
        return fbVAtMin > 0.0 && fbVAtMax > 0.0 && Math.abs(fbVAtMax - fbVAtMin) >= Math.max(1e-3, fbMinSpanV);
    }

    /** Step 9 sensor pass: the windowed wheel speed and the hood feedback. */
    public void read(ShooterInputs in, double tS, double dtS) {
        if (in.connected) {
            speed.add(tS, in.wheelCounts);
        }
        wheelRadPerS = speed.valid() ? speed.countsPerS() / MAIN_COUNTS_PER_RAD : 0.0;
        double v = in.hoodFeedbackV;
        boolean ok = in.connected && feedbackMapSet() && !Double.isNaN(v) && !Double.isInfinite(v);
        double rad = ok ? HOOD_LOW_RAD + (v - fbVAtMin) * (HOOD_HIGH_RAD - HOOD_LOW_RAD) / (fbVAtMax - fbVAtMin) : Double.NaN;
        if (ok && (rad < HOOD_LOW_RAD - fbMarginRad || rad > HOOD_HIGH_RAD + fbMarginRad)) {
            ok = false;
            rad = Double.NaN;
        }
        hoodRateRadPerS = ok && !Double.isNaN(lastHoodRad) && dtS > 0.0 ? (rad - lastHoodRad) / dtS : 0.0;
        feedbackValid = ok;
        hoodRad = rad;
        lastHoodRad = rad;
    }

    /** Step 11: the flywheel through its control (measured uncapped {@code dt}) and the hood position. */
    public void apply(ShooterInputs in, double batteryV, double dtS, ShooterOutputs out) {
        double band = nectar ? readyBandNectar : readyBandPollen;
        ctl.atSpeedBand(band, band, 1.0).bangBang(bangBang, bangFeedforwardScale);
        ctl.gains().set(kP, kI, 0.0, kS, kV, kA, 0.0);
        double cps = speed.valid() ? speed.countsPerS() : in.wheelCountsPerS;
        if (targetRadPerS > 0.0) {
            ctl.velocity(targetRadPerS);
        } else {
            ctl.stop();
        }
        double p = ctl.update(in.wheelCounts, cps, batteryV, dtS);
        out.wheelPower = targetRadPerS > 0.0 ? Math.max(0.0, p) : 0.0;
        if (!Double.isNaN(hoodCmdRad)) {
            double pos = servoFor(hoodCmdRad);
            out.hoodCommanded = true;
            out.hoodPos = Math.max(0.0, Math.min(1.0, pos));
        } else {
            out.hoodCommanded = false;
        }
    }

    /** The wheel at speed inside the piece's band (Kinetic's at-speed band). */
    public boolean atSpeed() {
        return targetRadPerS > 0.0 && ctl.atTarget();
    }

    public double wheelRadPerS() {
        return wheelRadPerS;
    }

    public double targetRadPerS() {
        return targetRadPerS;
    }

    public boolean hoodFeedbackValid() {
        return feedbackValid;
    }

    /** The hood angle from the feedback (rad); NaN while invalid. */
    public double hoodRad() {
        return hoodRad;
    }

    public double hoodRateRadPerS() {
        return hoodRateRadPerS;
    }

    /** The last hood command (rad); NaN when none. */
    public double hoodCommandRad() {
        return hoodCmdRad;
    }

    public boolean hoodStowed() {
        return hoodStow;
    }

    public FlywheelSpeed speed() {
        return speed;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
