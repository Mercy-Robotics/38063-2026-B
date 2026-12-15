package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The turret's encoder zero (ARCHITECTURE.md 7.3 and 10.4; adapted from the skeleton's {@code TurretZero} and the jump
 * idea of {@code TurretStallWatch}). There is no zero switch and no potentiometer: the zero is an <b>offset</b> in Through
 * Bore counts, {@code angle = (raw - offset) / COUNTS_PER_RAD}, stored here and <b>never written to the encoder</b>.
 * <ul>
 *   <li><b>INIT confirm</b> ({@link #confirmAtStop}): the team set the turret by hand on the -200 deg ZERO stop and held
 *       the right stick 1 s (PORT-MAP.md 6.3 and 6.4): {@code offset = raw - stop x COUNTS_PER_RAD}. No motion.</li>
 *   <li><b>Jump watch</b> ({@link #update}): a raw count that moves farther in one loop than the turret can turn is a
 *       jump. A jump to about 0 while the turret is still (by command and by the last velocity), with the last raw count
 *       known, is the Control Hub reset's signature: the turret has not moved, so the <b>arithmetic repair</b>
 *       {@code offset = offset - lastRaw} keeps the zero VALID ({@code ZERO_REPAIRED}). Any other jump, or no last raw
 *       count, makes the zero INVALID ({@code ZERO_LOST}). A turret turning fast through raw 0 is continuous, never a
 *       jump.</li>
 *   <li><b>Static hand-off</b> ({@link Carry}, AUTO to TeleOp in one app process): accepted only if the first TeleOp raw
 *       count is within {@link #handoffRawTolCounts} of the stored last raw count and the carry is younger than
 *       {@link #handoffMaxAgeS}; a new raw count of about 0 is repaired as above; anything else is INVALID.</li>
 *   <li><b>Re-home</b> ({@link #setFromRehome}): {@code TurretRehome} found the stop after START.</li>
 * </ul>
 * A non-finite raw count is missing (G24): no jump check, no angle. Pure, SI, allocation-free per loop.
 */
@PortedFrom(value = "skeleton:logic/turret/TurretZero.java")
public final class TurretZero {
    /** VALID: shots and aim allowed; INVALID: no turret power and no shots (amber LED, {@code ZERO_INVALID}). */
    public enum State { INVALID, VALID }

    /** Where the zero came from. */
    public enum Source { NONE, HAND_AT_STOP, REHOMED, HANDOFF, REPAIRED }

    /** One-loop events for the log. */
    public enum Event { NONE, CONFIRMED, ZERO_REPAIRED, ZERO_LOST, HANDOFF_ACCEPTED, HANDOFF_REJECTED, HANDOFF_EXPIRED, REHOMED }

    /**
     * The process-wide carry from AUTO STOP to TeleOp INIT (written every loop while VALID). The static that holds it is
     * the OpMode shell's (CORE phase B, {@code mutable-statics.txt}); this class only reads and writes the object.
     */
    public static final class Carry {
        public boolean valid;
        public double offsetCounts;
        public long lastRaw;
        /** The loop clock's own base (ns) when written. */
        public long writtenNs;

        public void clear() {
            valid = false;
        }
    }

    /** Through Bore counts per turret radian (CAD: 8192 x 2.75 / 2 pi) [VERIFY]. */
    public static final double COUNTS_PER_RAD = QbConfig.Turret.COUNTS_PER_RAD;
    /** The ZERO stop: -200 deg (CAD) [VERIFY with the stop shoe's measured press-in]. */
    public static final double STOP_NEG_RAD = QbConfig.Turret.ZERO_STOP_RAD;

    // ------------------------------------------------------------------------------------------- tunables (Turret.*)
    /** A raw count within this of 0 counts as "about 0" for the repair (counts) [TUNE]. */
    public double zeroRawTolCounts = 40.0;
    /** The fastest the turret can turn (rad/s): a larger one-loop move is a jump [est from the 300 deg/s servo]. */
    public double maxRadPerS = QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * 1.5;
    /** Extra counts allowed per loop on top of the speed bound [TUNE]. */
    public double jumpMarginCounts = 60.0;
    /** "Still": last velocity under this (rad/s) and the command under {@link #stillPower} [TUNE]. */
    public double stillRadPerS = 0.05;
    /** "Still": the command under this power [TUNE]. */
    public double stillPower = 0.05;
    /** The hand-off's raw-count tolerance (counts) [TUNE]. */
    public double handoffRawTolCounts = 30.0;
    /** The static hand-off expires after this (s) (TEST-PLAN.md 4.10: 30 s) [TUNE]. */
    public double handoffMaxAgeS = 30.0;

    private int[] slots;

    private State state = State.INVALID;
    private Source source = Source.NONE;
    private Event event = Event.NONE;
    private double offsetCounts;
    private long lastRaw;
    private boolean haveLastRaw;
    private double lastVelRadPerS;
    private double lastCommand;

    /** The bound tunables ({@code QbTuning.Turret}); the jump-watch thresholds are code constants [est]. */
    private static final String[] NAMES = {"Turret.HANDOFF_RAW_TOL"};

    /** Looks the tunable slots up once (setup). */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables (each loop; allocation-free). */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        handoffRawTolCounts = Superstructure.read(v, slots[0], handoffRawTolCounts);
    }

    /** The INIT confirm on the -200 deg stop (no motion): VALID. */
    public void confirmAtStop(long raw) {
        offsetCounts = raw - STOP_NEG_RAD * COUNTS_PER_RAD;
        state = State.VALID;
        source = Source.HAND_AT_STOP;
        event = Event.CONFIRMED;
        lastRaw = raw;
        haveLastRaw = true;
    }

    /** {@code TurretRehome} recognized the -200 deg stop at {@code raw} (plus the measured press-in, in the stop angle). */
    public void setFromRehome(long raw) {
        offsetCounts = raw - STOP_NEG_RAD * COUNTS_PER_RAD;
        state = State.VALID;
        source = Source.REHOMED;
        event = Event.REHOMED;
        lastRaw = raw;
        haveLastRaw = true;
    }

    /** The zero is no longer trusted (a re-home mismatch, a restart with no carry). */
    public void invalidate() {
        if (state == State.VALID) {
            event = Event.ZERO_LOST;
        }
        state = State.INVALID;
    }

    /**
     * TeleOp INIT: the carry from AUTO. Accepted when it is fresh and the raw count is continuous with it; a raw count of
     * about 0 is the arithmetic repair; anything else is INVALID.
     */
    public void acceptHandoff(Carry c, long rawNow, long nowNs) {
        if (c == null || !c.valid) {
            state = State.INVALID;
            source = Source.NONE;
            event = Event.HANDOFF_REJECTED;
            return;
        }
        double ageS = (nowNs - c.writtenNs) * 1e-9;
        if (ageS > handoffMaxAgeS || ageS < 0.0) {
            state = State.INVALID;
            source = Source.NONE;
            event = Event.HANDOFF_EXPIRED;
            return;
        }
        if (Math.abs(rawNow - c.lastRaw) <= handoffRawTolCounts) {
            offsetCounts = c.offsetCounts;
            state = State.VALID;
            source = Source.HANDOFF;
            event = Event.HANDOFF_ACCEPTED;
        } else if (Math.abs(rawNow) <= zeroRawTolCounts) {
            offsetCounts = c.offsetCounts - c.lastRaw;
            state = State.VALID;
            source = Source.REPAIRED;
            event = Event.ZERO_REPAIRED;
        } else {
            state = State.INVALID;
            source = Source.NONE;
            event = Event.HANDOFF_REJECTED;
        }
        lastRaw = rawNow;
        haveLastRaw = true;
    }

    /** Writes the carry (every loop while VALID; the shell owns the static). */
    public void writeCarry(Carry c, long nowNs) {
        if (c == null) {
            return;
        }
        c.valid = state == State.VALID && haveLastRaw;
        c.offsetCounts = offsetCounts;
        c.lastRaw = lastRaw;
        c.writtenNs = nowNs;
    }

    /**
     * One loop: the jump watch.
     *
     * @param raw          this loop's raw count (ignored when {@code rawValid} is false)
     * @param rawValid     the count is fresh and finite (CH bulk read ok)
     * @param velRadPerS   the measured turret speed this loop (rad/s; NaN = missing)
     * @param commandPower last loop's turret power
     * @param dtS          the measured loop step (s)
     */
    public void update(long raw, boolean rawValid, double velRadPerS, double commandPower, double dtS) {
        event = Event.NONE;
        if (!rawValid) {
            return;
        }
        if (haveLastRaw) {
            double dt = dtS > 0.0 && !Double.isNaN(dtS) ? dtS : 0.0;
            double maxMove = maxRadPerS * dt * COUNTS_PER_RAD + jumpMarginCounts;
            long move = raw - lastRaw;
            if (Math.abs(move) > maxMove) {
                boolean still = Math.abs(lastVelRadPerS) <= stillRadPerS && Math.abs(lastCommand) <= stillPower;
                if (Math.abs(raw) <= zeroRawTolCounts && still) {
                    // A reset to about 0 while still: the last raw count maps to the same angle.
                    offsetCounts = offsetCounts - lastRaw;
                    if (state == State.VALID) {
                        source = Source.REPAIRED;
                        event = Event.ZERO_REPAIRED;
                    }
                } else if (state == State.VALID) {
                    state = State.INVALID;
                    event = Event.ZERO_LOST;
                }
            }
        } else if (state == State.VALID) {
            // No last raw count to compare with: nothing to repair from.
            state = State.INVALID;
            event = Event.ZERO_LOST;
        }
        lastRaw = raw;
        haveLastRaw = true;
        lastVelRadPerS = Double.isNaN(velRadPerS) ? 0.0 : velRadPerS;
        lastCommand = Double.isNaN(commandPower) ? 0.0 : commandPower;
    }

    /** Forgets the last raw count (an app restart: the next jump cannot be repaired). */
    public void forgetLastRaw() {
        haveLastRaw = false;
    }

    /** The turret angle (rad) of a raw count; NaN while INVALID. */
    public double angleRad(long raw) {
        return state == State.VALID ? (raw - offsetCounts) / COUNTS_PER_RAD : Double.NaN;
    }

    /** The turret angle (rad) of a raw count with the stored offset, valid or not (re-home SEEK uses relative counts). */
    public double rawAngleRad(long raw) {
        return (raw - offsetCounts) / COUNTS_PER_RAD;
    }

    public boolean valid() {
        return state == State.VALID;
    }

    public State state() {
        return state;
    }

    public Source source() {
        return source;
    }

    public Event event() {
        return event;
    }

    /** The offset (counts): true angle = (raw - offset) / COUNTS_PER_RAD. */
    public double offsetCounts() {
        return offsetCounts;
    }

    public long lastRaw() {
        return lastRaw;
    }

    public boolean haveLastRaw() {
        return haveLastRaw;
    }
}
