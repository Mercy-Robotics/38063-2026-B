package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret's zero: an offset in Through Bore counts, never written to the encoder. The turret has no zero switch.
 * <ul>
 * <li>INIT confirm: the team set the turret by hand on the -200 deg stop.</li>
 * <li>Jump watch: a count that moves farther in one loop than the turret can turn. A jump to about 0 while the turret
 * is still is a Control Hub reset, which the last count repairs; any other jump makes the zero INVALID.</li>
 * <li>Hand-off from AUTO to TeleOp through {@link Carry}.</li>
 * <li>Re-home: {@link TurretRehome} found the stop after START.</li>
 * </ul>
 */
public final class TurretZero {
    /** INVALID: no turret power and no shots. */
    public enum State { INVALID, VALID }

    public enum Source { NONE, HAND_AT_STOP, REHOMED, HANDOFF, REPAIRED }

    public enum Event {
        NONE, CONFIRMED, ZERO_REPAIRED, ZERO_LOST, HANDOFF_ACCEPTED, HANDOFF_REJECTED, HANDOFF_EXPIRED, REHOMED
    }

    /** The carry from AUTO STOP to TeleOp INIT; the caller owns the static that holds it. */
    public static final class Carry {
        public boolean valid;
        public double offsetCounts;
        public long lastRaw;
        /** Loop clock (ns). */
        public long writtenNs;

        public void clear() {
            valid = false;
        }
    }

    /** VERIFY */
    public static final double COUNTS_PER_RAD = QbConfig.Turret.COUNTS_PER_RAD;
    /** The -200 deg stop. VERIFY with the stop shoe's press-in. */
    public static final double STOP_NEG_RAD = QbConfig.Turret.ZERO_STOP_RAD;

    /** A raw count within this of 0 counts as "about 0" (counts). */
    public double zeroRawTolCounts = 40.0;
    /** A larger one-loop move is a jump. */
    public double maxRadPerS = QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * 1.5;
    /** Added to the speed bound each loop (counts). */
    public double jumpMarginCounts = 60.0;
    /** "Still": the last velocity and the command are under these. */
    public double stillRadPerS = 0.05;
    public double stillPower = 0.05;
    /** A new count this near the carried one is continuous (counts). */
    public double handoffRawTolCounts = 50.0;
    /** An older carry is refused (s). */
    public double handoffMaxAgeS = 30.0;

    private State state = State.INVALID;
    private Source source = Source.NONE;
    private Event event = Event.NONE;
    private double offsetCounts;
    private long lastRaw;
    private boolean haveLastRaw;
    private double lastVelRadPerS;
    private double lastCommand;

    /** The team set the turret on the -200 deg stop. */
    public void confirmAtStop(long raw) {
        setAtStop(raw, Source.HAND_AT_STOP, Event.CONFIRMED);
    }

    /** The re-home stalled on the -200 deg stop at {@code raw}. */
    public void setFromRehome(long raw) {
        setAtStop(raw, Source.REHOMED, Event.REHOMED);
    }

    private void setAtStop(long raw, Source from, Event e) {
        offsetCounts = raw - STOP_NEG_RAD * COUNTS_PER_RAD;
        state = State.VALID;
        source = from;
        event = e;
        lastRaw = raw;
        haveLastRaw = true;
    }

    public void invalidate() {
        if (state == State.VALID) {
            event = Event.ZERO_LOST;
        }
        state = State.INVALID;
    }

    /** TeleOp INIT: accepts a fresh carry when the raw count is continuous with it or can be repaired. */
    public void acceptHandoff(Carry c, long rawNow, long nowNs) {
        state = State.INVALID;
        source = Source.NONE;
        event = Event.HANDOFF_REJECTED;
        if (c == null || !c.valid) {
            return;
        }
        double ageS = (nowNs - c.writtenNs) * 1e-9;
        if (ageS > handoffMaxAgeS || ageS < 0.0) {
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
        }
        lastRaw = rawNow;
        haveLastRaw = true;
    }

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
     * @param rawValid false: a missing reading, so no check
     * @param velRadPerS measured turret speed (NaN = missing)
     * @param commandPower last loop's turret power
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
                    // a reset to about 0 while still: the last raw count maps to the same angle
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
            // no last raw count to compare with
            state = State.INVALID;
            event = Event.ZERO_LOST;
        }
        lastRaw = raw;
        haveLastRaw = true;
        lastVelRadPerS = Double.isNaN(velRadPerS) ? 0.0 : velRadPerS;
        lastCommand = Double.isNaN(commandPower) ? 0.0 : commandPower;
    }

    public double angleRad(long raw) {
        return state == State.VALID ? (raw - offsetCounts) / COUNTS_PER_RAD : Double.NaN;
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

    public double offsetCounts() {
        return offsetCounts;
    }
}
