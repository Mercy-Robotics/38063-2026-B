package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;

/**
 * The flywheel (a Kinetic FLYWHEEL control in main-shaft rad/s, fed the windowed {@link FlywheelSpeed}) and the hood
 * servo. The hood command and its feedback each use a two-point map. Until the feedback map is measured the feedback is
 * invalid: solved shots refuse, and the presets trust the command.
 */
public final class Shooter {
    /** Main-shaft counts per radian. */
    public static final double MAIN_COUNTS_PER_RAD = QbConfig.Shooter.MAIN_COUNTS_PER_REV / (2.0 * Math.PI);
    public static final double HOOD_LOW_RAD = QbConfig.Hood.STOP_LOW_RAD;
    public static final double HOOD_HIGH_RAD = QbConfig.Hood.STOP_HIGH_RAD;
    public static final double HOOD_SOFT_LOW_RAD = QbConfig.Hood.SOFT_LOW_RAD;
    public static final double HOOD_SOFT_HIGH_RAD = QbConfig.Hood.SOFT_HIGH_RAD;

    public double kP = 0.0;
    public double kI = 0.0;
    public double kS = 0.0;
    /** Volts per main-shaft rad/s. */
    public double kV = 12.0 / (QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO);
    public double kA = 0.0;
    /** Bang-bang below the target speed. */
    public boolean bangBang = false;
    public double bangFeedforwardScale = 1.0;
    /** The at-speed band (fraction of the target). */
    public double readyBandPollen = 0.02;
    public double readyBandNectar = 0.03;
    /** s */
    public double speedWindowS = 0.1;
    /** Hood feedback volts at the low and the high stop; 0 = not set. MEASURE */
    public double fbVAtMin = 0.0;
    public double fbVAtMax = 0.0;
    /** A smaller span between the two counts as not set (V). */
    public double fbMinSpanV = 0.3;
    /** Hood servo positions at the low and the high stop. MEASURE */
    public double servoAtLowStop = 0.30;
    public double servoAtHighStop = 0.30 + QbConfig.Hood.RATIO * (HOOD_HIGH_RAD - HOOD_LOW_RAD) / Math.toRadians(355.0);
    /** Feedback farther than this outside the map is invalid (rad). */
    public double fbMarginRad = Math.toRadians(3.0);

    private static final String[] NAMES = {
            "Shooter.READY_BAND_POLLEN", "Shooter.READY_BAND_NECTAR", "Hood.FB_V_AT_MIN", "Hood.FB_V_AT_MAX",
            "Shooter.KP", "Shooter.KS", "Shooter.KV", "Hood.SERVO_AT_LOW_STOP", "Hood.SERVO_AT_HIGH_STOP"};
    private final Tunables tunables = new Tunables(NAMES);
    private final KineticMechanismControl ctl;
    private final FlywheelSpeed speed;
    private double targetRadPerS;
    private boolean nectar;
    private double hoodCmdRad = Double.NaN;
    private boolean feedbackValid;
    private double hoodRad = Double.NaN;
    private double lastHoodRad = Double.NaN;
    private double hoodRateRadPerS;
    private double wheelRadPerS;
    private final FlywheelSpeed sampled;

    public static Shooter create(KineticPort port) {
        return new Shooter(port.mechanismControl("Flywheel", KineticMechanismControl.Type.FLYWHEEL));
    }

    public Shooter(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Flywheel", KineticMechanismControl.Type.FLYWHEEL);
        this.ctl.units("rad").ticksPerUnit(MAIN_COUNTS_PER_RAD).maxPower(1.0);
        // the live port hands back a cached control: forget the last OpMode's state
        this.ctl.stop();
        this.speed = new FlywheelSpeed(speedWindowS);
        this.sampled = new FlywheelSpeed(speedWindowS);
    }

    public void fill(TuningView v) {
        if (!tunables.use(v)) {
            return;
        }
        readyBandPollen = tunables.get(0, readyBandPollen);
        readyBandNectar = tunables.get(1, readyBandNectar);
        fbVAtMin = tunables.get(2, fbVAtMin);
        fbVAtMax = tunables.get(3, fbVAtMax);
        kP = tunables.get(4, kP);
        kS = tunables.get(5, kS);
        kV = tunables.get(6, kV);
        servoAtLowStop = tunables.get(7, servoAtLowStop);
        servoAtHighStop = tunables.get(8, servoAtHighStop);
    }

    /** Main-shaft rad/s; 0 or NaN = coast. */
    public void spin(double mainRadPerS, boolean nectarBand) {
        targetRadPerS = Double.isNaN(mainRadPerS) || Double.isInfinite(mainRadPerS) ? 0.0 : Math.max(0.0, mainRadPerS);
        nectar = nectarBand;
    }

    /** Clamped to the soft limits; NaN = no hood command this loop. */
    public void hood(double rad) {
        hoodCmdRad = Double.isNaN(rad) || Double.isInfinite(rad) ? Double.NaN
                : Math.max(HOOD_SOFT_LOW_RAD, Math.min(HOOD_SOFT_HIGH_RAD, rad));
    }

    /** The hood on its high stop (R103). */
    public void stowHood() {
        hoodCmdRad = HOOD_HIGH_RAD;
    }

    public double servoFor(double rad) {
        return servoAtLowStop
                + (rad - HOOD_LOW_RAD) * (servoAtHighStop - servoAtLowStop) / (HOOD_HIGH_RAD - HOOD_LOW_RAD);
    }

    public boolean feedbackMapSet() {
        return fbVAtMin > 0.0 && fbVAtMax > 0.0 && Math.abs(fbVAtMax - fbVAtMin) >= Math.max(1e-3, fbMinSpanV);
    }

    public void read(ShooterInputs in, double tS, double dtS) {
        if (in.connected) {
            speed.add(tS, in.wheelCounts);
            sampled.add(in.sampleNs * 1e-9, in.wheelCounts);
        }
        wheelRadPerS = speed.valid() ? speed.countsPerS() / MAIN_COUNTS_PER_RAD : 0.0;
        double v = in.hoodFeedbackV;
        boolean ok = in.connected && feedbackMapSet() && !Double.isNaN(v) && !Double.isInfinite(v);
        double rad = ok
                ? HOOD_LOW_RAD + (v - fbVAtMin) * (HOOD_HIGH_RAD - HOOD_LOW_RAD) / (fbVAtMax - fbVAtMin) : Double.NaN;
        if (ok && (rad < HOOD_LOW_RAD - fbMarginRad || rad > HOOD_HIGH_RAD + fbMarginRad)) {
            ok = false;
            rad = Double.NaN;
        }
        hoodRateRadPerS = ok && !Double.isNaN(lastHoodRad) && dtS > 0.0 ? (rad - lastHoodRad) / dtS : 0.0;
        feedbackValid = ok;
        hoodRad = rad;
        lastHoodRad = rad;
    }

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
        out.hoodCommanded = !Double.isNaN(hoodCmdRad);
        if (out.hoodCommanded) {
            out.hoodPos = Math.max(0.0, Math.min(1.0, servoFor(hoodCmdRad)));
        }
    }

    public double wheelRadPerS() {
        return wheelRadPerS;
    }

    /** The speed timed by the encoder's own read: the loop's time moves against it by up to 2% of a reading. */
    public double sampledRadPerS() {
        return sampled.valid() ? sampled.countsPerS() / MAIN_COUNTS_PER_RAD : Double.NaN;
    }

    public double targetRadPerS() {
        return targetRadPerS;
    }

    public boolean hoodFeedbackValid() {
        return feedbackValid;
    }

    /** rad; NaN while invalid. */
    public double hoodRad() {
        return hoodRad;
    }

    public double hoodRateRadPerS() {
        return hoodRateRadPerS;
    }

    /** The last command (rad); NaN when none. */
    public double hoodCommandRad() {
        return hoodCmdRad;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
