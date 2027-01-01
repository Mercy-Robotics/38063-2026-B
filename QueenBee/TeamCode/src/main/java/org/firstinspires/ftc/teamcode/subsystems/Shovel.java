package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;

/**
 * The FLOWER shovel actuator, one Axon (PROVISIONAL [VERIFY SHOVEL-v2]). {@code ShovelMachine} decides; this class maps
 * and is the only writer of {@link ShovelOutputs}. Servo degrees count from the STOW contact, and alpha is the bed
 * angle (0 at INSERT).
 * DRAIN is commanded from the INSERT reading taken on this dock, so backlash, pot offset, and a slipped hub stay out of
 * the angle. The feedback is NaN until both map voltages are measured.
 */
public final class Shovel {
    /** From STOW toward INSERT, +1 or -1. VERIFY */
    public static final int SERVO_SIGN = -1;
    /** Servo degrees per unit of position. VERIFY */
    public static final double SERVO_DEG_PER_UNIT = 355.0;

    public enum Drive { NONE, HOLD_POSITION, LIMP }

    /** Alpha at the STOW contact (deg). VERIFY */
    public double stowAlphaDeg = 180.0;
    /** Alpha at INSERT, the shoes on the tile (deg). VERIFY */
    public double insertAlphaDeg = 0.0;
    /** Shaft degrees per servo degree: 24T servo gear, 20T shaft gear. */
    public double shaftPerServo = 24.0 / 20.0;
    public double servoDegPerUnit = SERVO_DEG_PER_UNIT;
    /** Servo position at the STOW contact. MEASURE */
    public double stowServoPos = 0.95;
    public double servoSign = SERVO_SIGN;
    /** Feedback volts at the STOW contact; 0 = not measured. MEASURE */
    public double fbVAtStow = 0.0;
    /** Feedback volts at INSERT; 0 = not measured. MEASURE */
    public double fbVAtInsert = 0.0;

    /** A smaller span between the two counts as not measured (V). */
    public static final double FB_MIN_SPAN_V = 0.05;
    /**
     * The STOW hold, this far (servo deg) on the free side of the measured contact, so it never pushes. Above the error
     * of the averaged contact reading (0.3 at 10 mV of noise); under 1.6, or the pose no longer reads STOW. VERIFY
     */
    public static final double STOW_HOLD_SHORT_DEG = 1.0;

    /** Readings in {@link #meanAlphaRad}: 0.2 s of 20 ms loops. 10 mV of noise drops from 1.3 to 0.4 deg alpha. */
    public static final int MEAN_READINGS = 10;

    private static final String[] NAMES = {
            "Shovel.STOW_SERVO_POS", "Shovel.FB_V_AT_STOW", "Shovel.FB_V_AT_INSERT"};

    private final Tunables tunables = new Tunables(NAMES);
    private Drive drive = Drive.NONE;
    /** The last apply() that sent anything sent a position, not limp. */
    private boolean powered;
    private double stowHoldDeg = Double.NaN;
    private double cmdServoDeg = Double.NaN;
    private double stowRefV = Double.NaN;
    private double insertRefServoDeg = Double.NaN;
    private double servoDeg = Double.NaN;
    private double lastServoDeg = Double.NaN;
    private double servoRateDegPerS;
    private double volts = Double.NaN;
    private boolean feedbackOk;
    /** The last {@link #MEAN_READINGS} volts. */
    private final double[] recentV = new double[MEAN_READINGS];
    private int recentCount;
    private double restSinceS = Double.NaN;
    private double restSumV;
    private int restCount;
    /** The mean volts of the last full window of {@link #still}; NaN before one. */
    private double restV = Double.NaN;

    /** False while STOW_SERVO_POS is the placeholder: where a command would send the servo is unknown, so never power it. */
    public boolean stowMeasured() {
        return stowServoPos != HealthReport.PLACEHOLDER_SHOVEL_STOW_SERVO_POS;
    }

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            stowServoPos = tunables.get(0, stowServoPos);
            fbVAtStow = tunables.get(1, fbVAtStow);
            fbVAtInsert = tunables.get(2, fbVAtInsert);
        }
    }

    public double servoDegFor(double alphaDeg) {
        return (stowAlphaDeg - alphaDeg) / shaftPerServo;
    }

    public double alphaFor(double servoDegFromStow) {
        return stowAlphaDeg - servoDegFromStow * shaftPerServo;
    }

    /** The nominal, before the seat reading. */
    public double insertServoDeg() {
        return servoDegFor(insertAlphaDeg);
    }

    /** Servo degrees for a drain alpha above INSERT; NaN without this dock's INSERT reading. */
    public double drainServoDeg(double drainAlphaDeg) {
        return Double.isNaN(insertRefServoDeg) ? Double.NaN : insertRefServoDeg - drainAlphaDeg / shaftPerServo;
    }

    public boolean feedbackMapSet() {
        return fbVAtStow > 0.0 && fbVAtInsert > 0.0 && Math.abs(fbVAtInsert - fbVAtStow) >= FB_MIN_SPAN_V;
    }

    /** Step 9. */
    public void read(ShovelInputs in, double dtS) {
        double v = in.connected ? in.feedback(0) : Double.NaN;
        volts = v;
        feedbackOk = !Double.isNaN(v) && !Double.isInfinite(v) && feedbackMapSet();
        if (feedbackOk) {
            servoDeg = servoDegAt(v);
            recentV[recentCount % MEAN_READINGS] = v;
            recentCount++;
        } else {
            servoDeg = Double.NaN;
            recentCount = 0;
        }
        servoRateDegPerS = feedbackOk && !Double.isNaN(lastServoDeg) && dtS > 0.0
                ? (servoDeg - lastServoDeg) / dtS : 0.0;
        lastServoDeg = servoDeg;
    }

    private double servoDegAt(double v) {
        double vStow = Double.isNaN(stowRefV) ? fbVAtStow : stowRefV;
        return (v - vStow) / (fbVAtInsert - fbVAtStow) * insertServoDeg();
    }

    /** A new move: {@link #still} starts over. */
    public void restartStill() {
        restSinceS = Double.NaN;
        restV = Double.NaN;
    }

    /**
     * At rest: the means of two windows in a row agree within {@code bandDeg} (servo deg). Means, because one reading
     * is too noisy: the hub reads in 1 mV steps, 0.11 deg, but 10 mV of noise is already 1.1 deg. Call it every loop.
     */
    public boolean still(double tS, double windowS, double bandDeg) {
        if (!feedbackOk) {
            restartStill();
            return false;
        }
        if (Double.isNaN(restSinceS)) {
            restSinceS = tS;
            restSumV = 0.0;
            restCount = 0;
        }
        restSumV += volts;
        restCount++;
        if (tS - restSinceS < windowS - 1e-9) {
            return false;
        }
        double before = restV;
        restV = restSumV / restCount;
        restSinceS = tS;
        restSumV = 0.0;
        restCount = 0;
        return Math.abs(servoDegAt(restV) - servoDegAt(before)) <= bandDeg;
    }

    /** The averaged volts at rest; the last reading when {@link #still} was not used. */
    private double restVolts() {
        return Double.isNaN(restV) ? volts : restV;
    }

    /** Alpha at rest, from the averaged reading; NaN when unknown. */
    public double restAlphaRad() {
        return feedbackOk ? Math.toRadians(alphaFor(servoDegAt(restVolts()))) : Double.NaN;
    }

    /** Holds a servo angle; a non-finite angle sends nothing. */
    public void command(double servoDegFromStow) {
        if (Double.isNaN(servoDegFromStow) || Double.isInfinite(servoDegFromStow)) {
            none();
            return;
        }
        cmdServoDeg = servoDegFromStow;
        drive = Drive.HOLD_POSITION;
    }

    public void commandAlpha(double alphaDeg) {
        command(servoDegFor(alphaDeg));
    }

    /** No signal: the seat at INSERT is limp. */
    public void limp() {
        drive = Drive.LIMP;
    }

    /** Nothing sent this loop; the last pulse, or limp, stays. */
    public void none() {
        drive = Drive.NONE;
    }

    /** Re-reads the STOW voltage while seated; false with no usable reading. */
    public boolean referenceStowHere() {
        if (Double.isNaN(volts) || Double.isInfinite(volts) || !feedbackMapSet()) {
            return false;
        }
        stowRefV = restVolts();
        stowHoldDeg = Math.max(0.0, commandedFrameDeg(stowRefV)) + STOW_HOLD_SHORT_DEG;
        return true;
    }

    /** The measured angle in the command's frame (the tuned STOW volts, not the re-read ones). */
    private double commandedFrameDeg(double v) {
        return (v - fbVAtStow) / (fbVAtInsert - fbVAtStow) * insertServoDeg();
    }

    /** Holds just short of the last measured STOW contact; limp if none was measured. */
    public void holdStow() {
        if (Double.isNaN(stowHoldDeg)) {
            limp();
        } else {
            command(stowHoldDeg);
        }
    }

    /** Stops a move where the bail is. A limp servo stays limp; without feedback nothing new is sent. */
    public void freeze() {
        if (powered) {
            command(feedbackOk ? commandedFrameDeg(volts) : Double.NaN);
        }
    }

    public boolean referenceInsert() {
        if (Double.isNaN(servoDeg)) {
            return false;
        }
        insertRefServoDeg = servoDegAt(restVolts());
        return true;
    }

    /** The INSERT reference is for one dock only. */
    public void forgetInsertReference() {
        insertRefServoDeg = Double.NaN;
    }

    /** Clamped to the servo range. */
    public double positionFor(double servoDegFromStow) {
        double p = stowServoPos + servoSign * servoDegFromStow / servoDegPerUnit;
        return p < 0.0 ? 0.0 : (p > 1.0 ? 1.0 : p);
    }

    public void apply(ShovelOutputs out) {
        switch (drive) {
            case HOLD_POSITION:
                powered = true;
                out.commanded = true;
                out.positionCmd = positionFor(cmdServoDeg);
                out.pwmEnabled = true;
                break;
            case LIMP:
                powered = false;
                out.commanded = false;
                out.pwmEnabled = false;
                break;
            default:
                out.commanded = false;
                out.pwmEnabled = true;
                break;
        }
    }

    public Drive drive() {
        return drive;
    }

    public double commandServoDeg() {
        return cmdServoDeg;
    }

    public double servoDeg() {
        return servoDeg;
    }

    /** NaN when unknown. */
    public double alphaDeg() {
        return Double.isNaN(servoDeg) ? Double.NaN : alphaFor(servoDeg);
    }

    public double servoRateDegPerS() {
        return servoRateDegPerS;
    }

    public boolean feedbackOk() {
        return feedbackOk;
    }

    public double insertReferenceServoDeg() {
        return insertRefServoDeg;
    }

    /** NaN when unknown. */
    public double alphaRad() {
        return Math.toRadians(alphaDeg());
    }

    /** {@link #STOW_HOLD_SHORT_DEG} as alpha. */
    public double stowHoldShortRad() {
        return Math.toRadians(STOW_HOLD_SHORT_DEG * shaftPerServo);
    }

    /** Alpha averaged over the last {@link #MEAN_READINGS}; NaN before that many. */
    public double meanAlphaRad() {
        if (recentCount < MEAN_READINGS) {
            return Double.NaN;
        }
        double sum = 0.0;
        for (double v : recentV) {
            sum += v;
        }
        return Math.toRadians(alphaFor(servoDegAt(sum / MEAN_READINGS)));
    }

    public void commandAlphaRad(double alphaRad) {
        commandAlpha(Math.toDegrees(alphaRad));
    }

    /** From this dock's INSERT reading; nothing is sent without one. */
    public void commandDrainRad(double drainAlphaRad) {
        command(drainServoDeg(Math.toDegrees(drainAlphaRad)));
    }

    /** From the STOW contact; NaN when unknown. */
    public double servoRad() {
        return Math.toRadians(servoDeg);
    }
}
