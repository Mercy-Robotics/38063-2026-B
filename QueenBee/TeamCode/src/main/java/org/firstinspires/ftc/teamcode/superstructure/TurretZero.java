package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret's zero: an offset in Through Bore counts, never written to the encoder. The turret has no zero switch.
 * <ul>
 * <li>INIT confirm: the team set the turret by hand on the +200 deg stop ({@link #START_STOP}).</li>
 * <li>Jump watch: a count that moves farther in one loop than the turret can turn. A jump to about 0 while the turret
 * is still is a Control Hub reset, which the last count repairs; any other jump makes the zero INVALID.</li>
 * <li>Dead encoder: an unplugged one still reads as connected, with a count that never changes. Power with no counts
 * makes the zero INVALID. A blocked turret looks the same, so one re-home follows: it must move the count, and find the
 * stop where the old zero says it is. That keeps the old zero. A jump in between loses the old zero.</li>
 * <li>Hand-off from AUTO to TeleOp through {@link Carry}.</li>
 * <li>Re-home: {@link TurretRehome} found the stop after START. With no old zero to match it may have been an obstacle,
 * so the zero is not {@link #checked} until the tags agree. The real angle is then never below {@link #angleRad}, so only
 * the +200 deg stop can come early: see {@link #provenRad}.</li>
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
    /** What every screen calls the stop the team starts on. */
    public static final String START_STOP = "LEFT stop (+200)";
    /** The +200 deg stop, where the team sets the turret by hand. VERIFY with the stop shoe's press-in. */
    public static final double STOP_POS_RAD = QbConfig.Turret.START_STOP_RAD;
    /** The -200 deg stop, where the re-home goes. VERIFY with the stop shoe's press-in. */
    public static final double STOP_NEG_RAD = QbConfig.Turret.ZERO_STOP_RAD;

    /** A raw count within this of 0 counts as "about 0" (counts). */
    public double zeroRawTolCounts = 40.0;
    /** A larger one-loop move is a jump. */
    public double maxRadPerS = QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * 1.5;
    /** Added to the speed bound each loop (counts). */
    public double jumpMarginCounts = 60.0;
    /**
     * The turret may have turned through missing readings up to this long (s). After a longer gap, or at a count it could
     * have reached from 0 since the last reading, the Control Hub may have reset, so only one loop's turn is allowed.
     * MEASURE: shorter than a hub restart.
     */
    public double maxGapS = 0.15;
    /** "Still": the last velocity and the command are under these. */
    public double stillRadPerS = 0.05;
    public double stillPower = 0.05;
    /** A new count this near the carried one is continuous (counts). */
    public double handoffRawTolCounts = 50.0;
    /** An older carry is refused (s). */
    public double handoffMaxAgeS = 30.0;

    /**
     * Above this power the turret must turn: over three times the friction (kS 0.06), and the re-home's cap, which it
     * already pushes onto the stop with. VERIFY
     */
    public double mustTurnPower = 0.2;
    /** Power one way for this long with fewer than {@link #mustTurnCounts} is a dead encoder (s). VERIFY */
    public double mustTurnS = 0.25;
    /** As {@link #mustTurnS} at the lower power an unchecked zero allows: an early +200 deg stop (s). VERIFY */
    public double earlyStopS = 1.0;
    /** About 0.5 deg; the slowest healthy turret moves over ten times as far. */
    public double mustTurnCounts = 30.0;

    /** A hand confirm replaces AUTO's carried zero only with the turret this near the stop by that zero (rad). */
    public double handConfirmTolRad = Math.toRadians(15.0);

    private State state = State.INVALID;
    /** The zero is AUTO's, and whether a confirm was refused for it. */
    private boolean carried;
    private boolean keptCarry;
    private Source source = Source.NONE;
    private Event event = Event.NONE;
    private double offsetCounts;
    private long lastRaw;
    private boolean haveLastRaw;
    /** Time of the missing readings since {@link #lastRaw} (s). */
    private double gapS;
    private boolean checked;
    /** The highest count the turret was at since the last jump. */
    private long highRaw;
    private double lastVelRadPerS;
    private double lastCommand;
    /**
     * A hand zero that the turret has not yet borne out by turning away from the start stop: on the other stop by
     * mistake it cannot, so until then its power is the re-home's.
     */
    private boolean unproven;
    private long unprovenRaw;
    /** A hand zero that no tag has been compared with yet: the turret may not have been on the stop. */
    private boolean untagged;
    public double provedRad = Math.toRadians(5.0);
    /** Power moved no counts, and the zero was not set since. */
    private boolean stuck;
    /** A hand zero stalled before it turned away: its old angle says nothing. */
    private boolean handStalled;
    /** {@link #offsetCounts} was good when the turret got stuck, and the count has not jumped since. */
    private boolean oldGood;
    /** And the count has still not moved. */
    private boolean encoderDead;
    private long stuckRaw;
    private double pushS;
    private double pushSign;
    private long pushRaw;

    /**
     * The team set the turret on the +200 deg stop. Refused while AUTO's carried zero puts the turret elsewhere: RS held
     * with the turret away from the stop must not move a good zero.
     */
    public void confirmAtStop(long raw) {
        if (confirmRefused(raw)) {
            keptCarry = true;
            return;
        }
        handStalled = false;
        setAtStop(raw, STOP_POS_RAD, Source.HAND_AT_STOP, Event.CONFIRMED);
    }

    /**
     * The re-home stalled on the -200 deg stop at {@code raw}. After {@link #stuck} the stall only confirms the old zero:
     * an obstacle just short of the stop must not move it.
     */
    public void setFromRehome(long raw) {
        double old = offsetCounts;
        boolean keep = stuck && oldGood;
        boolean keepChecked = keep && checked;
        setAtStop(raw, STOP_NEG_RAD, Source.REHOMED, Event.REHOMED);
        checked = keepChecked;
        if (keep) {
            offsetCounts = old;
        }
    }

    /** {@link #confirmAtStop} at this count would keep AUTO's zero. */
    public boolean confirmRefused(long raw) {
        return carried && state == State.VALID && Math.abs(angleRad(raw) - STOP_POS_RAD) > handConfirmTolRad;
    }

    /** A hand zero still held to the re-home's power. */
    public boolean unproven() {
        return unproven && state == State.VALID;
    }

    private void setAtStop(long raw, double stopRad, Source from, Event e) {
        unproven = from == Source.HAND_AT_STOP;
        untagged = unproven;
        unprovenRaw = raw;
        offsetCounts = raw - stopRad * COUNTS_PER_RAD;
        state = State.VALID;
        carried = false;
        keptCarry = false;
        source = from;
        event = e;
        stuck = false;
        encoderDead = false;
        pushS = 0.0;
        checked = true;
        highRaw = haveLastRaw ? Math.max(highRaw, raw) : raw;
        lastRaw = raw;
        haveLastRaw = true;
    }

    /** The tags agree with the zero. */
    public void confirmByTags() {
        checked = true;
        unproven = false;
        untagged = false;
    }

    /** A hand zero that no tag has been compared with yet. */
    public boolean untagged() {
        return untagged && checked && state == State.VALID;
    }

    public boolean checked() {
        return checked;
    }

    /** Free travel is proven up to this angle (rad): all of it once {@link #checked}, else what the turret has reached. */
    public double provenRad() {
        return checked ? Double.POSITIVE_INFINITY : (highRaw - offsetCounts) / COUNTS_PER_RAD;
    }

    /** A confirm was refused: AUTO's zero is kept. */
    public boolean keptCarry() {
        return keptCarry && state == State.VALID;
    }

    public void invalidate() {
        if (state == State.VALID) {
            event = Event.ZERO_LOST;
        }
        state = State.INVALID;
    }

    /**
     * TeleOp INIT: accepts a fresh carry when the raw count is continuous with it. A count that moved or reset may hide a
     * turret move, so it is refused and the turret re-homes.
     */
    public void acceptHandoff(Carry c, long rawNow, long nowNs) {
        state = State.INVALID;
        source = Source.NONE;
        event = Event.HANDOFF_REJECTED;
        carried = false;
        keptCarry = false;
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
            checked = true;
            carried = true;
            untagged = true; // AUTO's zero may be wrong by now: a tag looks again
            handStalled = false;
            unproven = false;
            source = Source.HANDOFF;
            event = Event.HANDOFF_ACCEPTED;
        }
        lastRaw = rawNow;
        haveLastRaw = true;
    }

    public void writeCarry(Carry c, long nowNs) {
        if (c == null) {
            return;
        }
        c.valid = state == State.VALID && haveLastRaw && checked && !unproven;
        c.offsetCounts = offsetCounts;
        c.lastRaw = lastRaw;
        c.writtenNs = nowNs;
    }

    /** {@link #update(long, boolean, double, double, double, double)} with a loop time that is not capped. */
    public void update(long raw, boolean rawValid, double velRadPerS, double commandPower, double dtS) {
        update(raw, rawValid, velRadPerS, commandPower, dtS, dtS);
    }

    /**
     * One loop: the jump watch.
     * @param rawValid false: a missing reading, so no check
     * @param velRadPerS measured turret speed (NaN = missing)
     * @param commandPower last loop's turret power
     * @param dtS the capped loop time
     * @param realDtS the whole loop time, for the length of a gap
     */
    public void update(long raw, boolean rawValid, double velRadPerS, double commandPower, double dtS, double realDtS) {
        event = Event.NONE;
        double loopS = dtS > 0.0 && !Double.isNaN(dtS) ? dtS : 0.0;
        if (!rawValid) {
            gapS += realDtS;
            return;
        }
        double maxMove = maxMoveCounts(loopS);
        if (gapS > 0.0 && gapS <= maxGapS && Math.abs(raw) > maxMoveCounts(gapS + realDtS)) {
            maxMove = maxMoveCounts(gapS + realDtS);
        }
        gapS = 0.0;
        highRaw = haveLastRaw ? Math.max(highRaw, raw) : raw;
        if (haveLastRaw) {
            long move = raw - lastRaw;
            if (Math.abs(move) > maxMove) {
                stuckRaw = raw; // a jump is no motion
                oldGood = false;
                highRaw = raw;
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
        if (encoderDead && Math.abs(raw - stuckRaw) >= mustTurnCounts) {
            encoderDead = false;
        }
        if (unproven && (unprovenRaw - raw) / COUNTS_PER_RAD >= provedRad) {
            unproven = false;
        }
        watchEncoder(raw, commandPower, dtS);
        lastRaw = raw;
        haveLastRaw = true;
        lastVelRadPerS = Double.isNaN(velRadPerS) ? 0.0 : velRadPerS;
        lastCommand = Double.isNaN(commandPower) ? 0.0 : commandPower;
    }

    /** The farthest the turret can turn in this time (counts). */
    private double maxMoveCounts(double timeS) {
        return maxRadPerS * timeS * COUNTS_PER_RAD + jumpMarginCounts;
    }

    private void watchEncoder(long raw, double power, double dtS) {
        // a push held to the cap toward a stop that may be right there: upward with an unchecked zero, down with a hand one
        double toStop = unproven && power < 0.0 ? -power : !checked ? power : 0.0;
        boolean capped = state == State.VALID && toStop > 0.9 * mustTurnPower && toStop <= mustTurnPower + 1e-9;
        double sign = capped || Math.abs(power) > mustTurnPower ? Math.signum(power) : 0.0;
        if (sign == 0.0 || sign != pushSign || Math.abs(raw - pushRaw) >= mustTurnCounts) {
            pushSign = sign;
            pushRaw = raw;
            pushS = 0.0;
            return;
        }
        // a long loop may have sent the power only at its end
        pushS += dtS > 0.0 ? Math.min(dtS, 0.05) : 0.0;
        if (pushS >= (capped ? earlyStopS : mustTurnS) - 1e-9) {
            handStalled = capped && unproven; // on the other stop by mistake
            oldGood = stuck ? oldGood : state == State.VALID && !handStalled;
            stuck = true;
            encoderDead = true;
            stuckRaw = raw;
            invalidate();
        }
    }

    /** Power moved no counts, and they have not moved since. */
    public boolean encoderDead() {
        return encoderDead;
    }

    public boolean handStalled() {
        return handStalled;
    }

    /** Power moved no counts, and the zero was not set since. */
    public boolean stuck() {
        return stuck;
    }

    /** While {@link #stuck}: the angle by the old zero (rad); NaN once the count jumped. */
    public double oldAngleRad(long raw) {
        return stuck && oldGood ? (raw - offsetCounts) / COUNTS_PER_RAD : Double.NaN;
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
