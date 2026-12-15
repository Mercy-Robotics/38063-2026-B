package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The FLOWER shovel v2 actuator (SHOVEL-SPEC-v2 8 and 16, PROVISIONAL [VERIFY SHOVEL-v2]; M5-PLAN.md 5): the
 * full-width bed on the front-corner pivots, turned by one Axon, the shaft at {@code SHAFT_PER_SERVO} x the servo.
 * FLOWER only, never a floor scoop. This class is the <b>only writer of {@link ShovelOutputs}</b>
 * ({@code ShovelOwnerTest}); {@code ShovelMachine} decides, this class maps and writes. Every number comes from
 * {@code QbTuning.Shovel} through the tuning view (each value [VERIFY SHOVEL-v2]); the fields below hold the start
 * values only until {@link #fill} runs.
 * <ul>
 *   <li><b>Bed angle alpha to servo degrees from the STOW contact</b>: {@code s = (STOW_ALPHA - alpha) /
 *       SHAFT_PER_SERVO} (STOW 0, GATE 137.27, INSERT 163.64 with the spec values).</li>
 *   <li><b>DRAIN</b> from the INSERT reading taken on this dock: {@code s = s_INSERT_read - alpha / SHAFT_PER_SERVO}
 *       (spec 16, F2), so backlash, pot offset, and a slipped hub stay out of the DRAIN angle.</li>
 *   <li><b>Servo degrees to servo position</b>: {@code pos = STOW_SERVO_POS + SERVO_SIGN x s / SERVO_DEG_PER_UNIT}
 *       [VERIFY the Axon's programmed range].</li>
 *   <li><b>Feedback</b>: the Axon's volts to servo degrees by the two-point map {@code FB_V_AT_STOW} (s = 0) and
 *       {@code FB_V_AT_INSERT} (s at INSERT) [MEASURE]; the STOW volts are re-read at each STOW seat
 *       ({@link #referenceStow}). The map is invalid until both points are set and apart; a missing or non-finite
 *       reading is NaN, never a value.</li>
 *   <li><b>Limp</b> ({@link #limp}): {@code pwmEnabled} false, nothing commanded (the INSERT seat and the STOW seat:
 *       spec 8.1, F2, F6, R203).</li>
 * </ul>
 * Allocation-free per loop.
 */
public final class Shovel {
    /** What the shovel sends this loop. */
    public enum Drive { NONE, HOLD_POSITION, LIMP }

    // ------------------------------------------------------------------------------------------- tunables (Shovel.*)
    /** Alpha at the STOW contact (deg) [VERIFY SHOVEL-v2]. */
    public double stowAlphaDeg = 180.0;
    /** Alpha at INSERT, the shoes on the tile (deg) [VERIFY SHOVEL-v2]. */
    public double insertAlphaDeg = 0.0;
    /** Shaft degrees per servo degree [VERIFY SHOVEL-v2]. */
    public double shaftPerServo = 1.1;
    /** Servo degrees per servo unit (the Axon's programmed range) [VERIFY SHOVEL-v2]. */
    public double servoDegPerUnit = 355.0;
    /** Servo position at the STOW contact [MEASURE]. */
    public double stowServoPos = 0.95;
    /** +1 or -1: the servo position direction from STOW toward INSERT [VERIFY SHOVEL-v2]. */
    public double servoSign = -1.0;
    /** Feedback volts at the STOW contact (0 = not measured) [MEASURE]. */
    public double fbVAtStow = 0.0;
    /** Feedback volts at INSERT (0 = not measured) [MEASURE]. */
    public double fbVAtInsert = 0.0;

    /** The smallest span between the two map volts that counts as set. */
    public static final double FB_MIN_SPAN_V = 0.05;

    private static final String[] NAMES = {
            "Shovel.STOW_ALPHA_DEG", "Shovel.INSERT_ALPHA_DEG", "Shovel.SHAFT_PER_SERVO", "Shovel.SERVO_DEG_PER_UNIT",
            "Shovel.STOW_SERVO_POS", "Shovel.SERVO_SIGN", "Shovel.FB_V_AT_STOW", "Shovel.FB_V_AT_INSERT"};

    private int[] slots;
    private Drive drive = Drive.NONE;
    private double cmdServoDeg = Double.NaN;
    private double stowRefV = Double.NaN;
    private double insertRefServoDeg = Double.NaN;
    private double servoDeg = Double.NaN;
    private double lastServoDeg = Double.NaN;
    private double servoRateDegPerS;
    private double volts = Double.NaN;
    private boolean feedbackOk;

    /** Looks the tunable slots up once (setup). */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables (each loop; allocation-free). */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        stowAlphaDeg = Superstructure.read(v, slots[0], stowAlphaDeg);
        insertAlphaDeg = Superstructure.read(v, slots[1], insertAlphaDeg);
        double spr = Superstructure.read(v, slots[2], shaftPerServo);
        shaftPerServo = spr > 0.1 ? spr : shaftPerServo;
        double dpu = Superstructure.read(v, slots[3], servoDegPerUnit);
        servoDegPerUnit = dpu > 1.0 ? dpu : servoDegPerUnit;
        stowServoPos = Superstructure.read(v, slots[4], stowServoPos);
        servoSign = Superstructure.readInt(v, slots[5], (int) servoSign) < 0 ? -1.0 : 1.0;
        fbVAtStow = Superstructure.read(v, slots[6], fbVAtStow);
        fbVAtInsert = Superstructure.read(v, slots[7], fbVAtInsert);
    }

    // ------------------------------------------------------------------------------------------- geometry
    /** Servo degrees from the STOW contact for a bed angle alpha (deg). */
    public double servoDegFor(double alphaDeg) {
        return (stowAlphaDeg - alphaDeg) / shaftPerServo;
    }

    /** Bed angle alpha (deg) for servo degrees from the STOW contact. */
    public double alphaFor(double servoDegFromStow) {
        return stowAlphaDeg - servoDegFromStow * shaftPerServo;
    }

    /** Servo degrees at INSERT (the nominal, before the seat reading). */
    public double insertServoDeg() {
        return servoDegFor(insertAlphaDeg);
    }

    /** DRAIN: servo degrees for a drain alpha above INSERT, from this dock's INSERT reading; NaN without a reading. */
    public double drainServoDeg(double drainAlphaDeg) {
        return Double.isNaN(insertRefServoDeg) ? Double.NaN : insertRefServoDeg - drainAlphaDeg / shaftPerServo;
    }

    /** The two-point feedback map is set (both volts measured and apart). */
    public boolean feedbackMapSet() {
        return fbVAtStow > 0.0 && fbVAtInsert > 0.0 && Math.abs(fbVAtInsert - fbVAtStow) >= FB_MIN_SPAN_V;
    }

    // ------------------------------------------------------------------------------------------- per loop
    /** Step 9 start: the feedback to servo degrees from the STOW contact (NaN when missing, non-finite, or unmapped). */
    public void read(ShovelInputs in, double dtS) {
        double v = in.connected ? in.feedback(0) : Double.NaN;
        volts = v;
        feedbackOk = !Double.isNaN(v) && !Double.isInfinite(v) && feedbackMapSet();
        if (feedbackOk) {
            double vStow = Double.isNaN(stowRefV) ? fbVAtStow : stowRefV;
            servoDeg = (v - vStow) / (fbVAtInsert - fbVAtStow) * insertServoDeg();
        } else {
            servoDeg = Double.NaN;
        }
        servoRateDegPerS = feedbackOk && !Double.isNaN(lastServoDeg) && dtS > 0.0
                ? (servoDeg - lastServoDeg) / dtS : 0.0;
        lastServoDeg = servoDeg;
    }

    /** Hold a servo angle (degrees from the STOW contact). A non-finite angle sends nothing. */
    public void command(double servoDegFromStow) {
        if (Double.isNaN(servoDegFromStow) || Double.isInfinite(servoDegFromStow)) {
            none();
            return;
        }
        cmdServoDeg = servoDegFromStow;
        drive = Drive.HOLD_POSITION;
    }

    /** Hold a bed angle alpha (deg). */
    public void commandAlpha(double alphaDeg) {
        command(servoDegFor(alphaDeg));
    }

    /** No signal (the seat at INSERT and at STOW). */
    public void limp() {
        drive = Drive.LIMP;
    }

    /** Nothing sent this loop (the last pulse, or limp, stays). */
    public void none() {
        drive = Drive.NONE;
    }

    /** Re-reads the STOW contact volts (seated on the pads). Returns false with no usable reading. */
    public boolean referenceStow(ShovelInputs in) {
        double v = in.connected ? in.feedback(0) : Double.NaN;
        if (Double.isNaN(v) || Double.isInfinite(v) || !feedbackMapSet()) {
            return false;
        }
        stowRefV = v;
        return true;
    }

    /** Reads the INSERT reference (shoes seated) from this loop's feedback. Returns false with no reading. */
    /** Re-reads the STOW reference from this loop's feedback (the bail seated on its STOW contact). */
    public boolean referenceStowHere() {
        if (Double.isNaN(volts) || Double.isInfinite(volts) || !feedbackMapSet()) {
            return false;
        }
        stowRefV = volts;
        return true;
    }

    public boolean referenceInsert() {
        if (Double.isNaN(servoDeg)) {
            return false;
        }
        insertRefServoDeg = servoDeg;
        return true;
    }

    /** The INSERT reference is for one dock only. */
    public void forgetInsertReference() {
        insertRefServoDeg = Double.NaN;
    }

    /** Servo position for servo degrees from the STOW contact, clamped to the servo range. */
    public double positionFor(double servoDegFromStow) {
        double p = stowServoPos + servoSign * servoDegFromStow / servoDegPerUnit;
        return p < 0.0 ? 0.0 : (p > 1.0 ? 1.0 : p);
    }

    /** Step 11: writes this loop's drive (the only shovel writer). */
    public void apply(ShovelOutputs out) {
        switch (drive) {
            case HOLD_POSITION:
                out.commanded = true;
                out.positionCmd = positionFor(cmdServoDeg);
                out.pwmEnabled = true;
                break;
            case LIMP:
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

    /** Measured servo degrees from the STOW contact (NaN when the feedback is missing or unmapped). */
    public double servoDeg() {
        return servoDeg;
    }

    /** Measured bed angle (deg), NaN when unknown. */
    public double alphaDeg() {
        return Double.isNaN(servoDeg) ? Double.NaN : alphaFor(servoDeg);
    }

    public double servoRateDegPerS() {
        return servoRateDegPerS;
    }

    public boolean feedbackOk() {
        return feedbackOk;
    }

    /** This loop's feedback volts (NaN when missing). */
    public double volts() {
        return volts;
    }

    public double insertReferenceServoDeg() {
        return insertRefServoDeg;
    }

    // ------------------------------------------------------------------------------------------- the SI view
    // The superstructure is an SI package (PORT-MAP.md P2): it reads and commands the bed angle in radians.

    /** Measured bed angle (rad), NaN when unknown. */
    public double alphaRad() {
        return Math.toRadians(alphaDeg());
    }

    /** Hold a bed angle (rad). */
    public void commandAlphaRad(double alphaRad) {
        commandAlpha(Math.toDegrees(alphaRad));
    }

    /** Hold DRAIN at a drain alpha (rad) from this dock's INSERT reading; nothing sent without a reading. */
    public void commandDrainRad(double drainAlphaRad) {
        command(drainServoDeg(Math.toDegrees(drainAlphaRad)));
    }

    /** Measured servo angle from the STOW contact (rad), NaN when unknown. */
    public double servoRad() {
        return Math.toRadians(servoDeg);
    }

    /** The INSERT reference of this dock (servo rad from the STOW contact), NaN when none. */
    public double insertReferenceServoRad() {
        return Math.toRadians(insertRefServoDeg);
    }
}
