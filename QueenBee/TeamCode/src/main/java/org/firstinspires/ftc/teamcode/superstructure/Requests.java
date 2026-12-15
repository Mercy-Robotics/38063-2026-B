package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

/**
 * This loop's asks (ARCHITECTURE.md 10.1; M5-PLAN.md 3.1): step 7's {@link RequestSource} fills it, step 9's
 * superstructure and step 10's TeleOp drive read it, and {@link #clear} empties it at the start of every loop (holds,
 * not toggles: a released hold is simply not asked again, so the goal falls back to {@link #setDefault} the same loop).
 * <p>
 * <b>The one priority table</b> (PORT-MAP.md 6.6) lives here, so SUPER and TELEOP share it. {@link #ask} keeps the best
 * ask per source tier as it goes; {@link #goal} then picks, allocation-free:
 * <ol>
 *   <li>a {@link Source#RULE} or {@link Source#FAULT} ask (G403, G404, EH_LOST) beats everything, the forced park
 *       included (row 1);</li>
 *   <li>a {@link Source#FORCED_PARK} ask beats every driver, assist, and AUTO goal (row 2), except the four reverse
 *       holds, which never drive and so keep working (rows 2 and 5): an eject that outranks the park goal wins;</li>
 *   <li>otherwise the highest {@link Goal#rank} wins (row 3: jam beats SCORE beats PARK beats FLOWER beats COLLECT);
 *       a tie keeps the earlier ask;</li>
 *   <li>no ask: the mode's default goal ({@link #setDefault}).</li>
 * </ol>
 * The turret re-home (row 4) is not a goal: it owns only the turret ({@link SuperState#rehomeOwnsTurret}) and never
 * changes the goal. The stick takeover of an assist (row 6) is the TeleOp drive's, not a goal.
 * <p>
 * Besides the goal: the hold flags (hold fire, the jam and reverse holds), the fire request with its {@link FireMode}
 * (G9), the MANUAL preset presses and lift hold, the shovel request, the TeleOp mode, the gamepad 2 target pick, the
 * INIT confirm, and the INIT ball-count entry. Preallocated; {@link #write} and {@link #read} give a fixed-size record.
 */
public final class Requests {
    /** Who asked. Code order is the log order: append only. */
    public enum Source {
        /** A driver hold (gamepad 1 or 2). */
        DRIVER,
        /** A TeleOp assist (score spot, FLOWER pull, park) running for a held button. */
        ASSIST,
        /** An AUTO task. */
        AUTO,
        /** The TeleOp forced park from its takeover to 0:00 (decision U2). */
        FORCED_PARK,
        /** A match-rule stop (G403 transition, G404 end). */
        RULE,
        /** A fault stop (EH_LOST and the like). */
        FAULT;

        private static final Source[] VALUES = values();

        public static Source of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : DRIVER;
        }

        /** A rule or fault stop: the top tier. */
        public boolean isStop() {
            return this == RULE || this == FAULT;
        }
    }

    /** What the shovel is asked for. FLOWER only, never a floor scoop. Code order is the log order: append only. */
    public enum ShovelAsk {
        /** Nothing: the shovel machine keeps its default pose (STOW, or GATE with balls aboard). */
        NONE,
        /** The FLOWER pull (LT at a FLOWER, or an AUTO FLOWER task): every deploy gate still applies. */
        FLOWER_PULL,
        /** MANUAL mode's shovel by hand (LT held): DEPLOY and INSERT, DRAIN when still; FLOWER only, empty robot only. */
        MANUAL_HAND;

        private static final ShovelAsk[] VALUES = values();

        public static ShovelAsk of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : NONE;
        }
    }

    /** Goal asks kept per loop; a further ask is dropped and {@link #overflowed} is set. */
    public static final int MAX_ASKS = 16;
    /** {@link #countEntry} when the driver entered nothing (the count stays UNKNOWN until the purge check). */
    public static final int NO_COUNT_ENTRY = -1;
    /** {@link #targetPick} when nothing is picked. */
    public static final int NO_PICK = -1;

    private static final Goal[] GOALS = Goal.values();
    private static final FireMode[] FIRE_MODES = FireMode.values();

    private final Goal[] askGoal = new Goal[MAX_ASKS];
    private final Source[] askSource = new Source[MAX_ASKS];
    private int askCount;
    private boolean overflow;
    private Goal defaultGoal = Goal.IDLE;

    // the best ask per tier (null: none this loop)
    private Goal stopGoal;
    private Source stopSource;
    private Goal parkGoal;
    private Goal ejectGoal;
    private Source ejectSource;
    private Goal otherGoal;
    private Source otherSource;

    // ---- the hold flags (PORT-MAP.md 6.2)
    /** D-pad left held: no auto-fire, and RT is vetoed (decision A2). */
    public boolean holdFire;
    /** Y held: indexer backward (a jam hold; beats shooting). */
    public boolean jamIndexer;
    /** B held: flywheel backward (a jam hold). */
    public boolean jamFlywheel;
    /** A held: intake roller backward. */
    public boolean reverseRoller;
    /** X held: gentle reverse of the roller and vectoring wheels. */
    public boolean gentleReverse;

    // ---- fire
    /** A shot is asked this loop (AUTO_SCORE's own auto-fire, AIM_ASSIST RT, MANUAL RT, or the D-pad up hand shot). */
    public boolean fireAsked;
    /** How the asked shot aims and which gate list it uses (G9). */
    public FireMode fireMode = FireMode.AUTO_SCORE;

    // ---- MANUAL
    /** MANUAL D-pad presses this loop: +1 one preset farther (up), -1 one nearer (down), 0 none. */
    public int presetStep;
    /** MANUAL D-pad left press: the preset back to its start distance. */
    public boolean presetReset;
    /** MANUAL D-pad right held: lift up (only under the still speed); released = down. */
    public boolean liftUpHold;

    // ---- shovel, mode, picker, INIT
    /** The shovel request (FLOWER only). */
    public ShovelAsk shovel = ShovelAsk.NONE;
    /** The LT hold stands for the "no loose ball in the sweep" check in TeleOp (G17; logged SWEEP_CLEAR_BY_DRIVER). */
    public boolean sweepClearByDriver;
    /** The TeleOp mode this loop. */
    public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
    /** The gamepad 2 target pick (an index into {@code TargetPicker}'s list), or {@link #NO_PICK}. */
    public int targetPick = NO_PICK;
    /** The INIT confirm (RS held 1 s): store the turret zero on its stop and arm the still-only Pinpoint gyro zero. */
    public boolean initConfirm;
    /** The INIT ball-count entry (0 to 4), or {@link #NO_COUNT_ENTRY}. */
    public int countEntry = NO_COUNT_ENTRY;
    /** The forced park has the robot at rest on its spot: PARK no longer holds fire (6.6 row 7). */
    public boolean parkedAtSpot;

    public Requests() {
        clear();
    }

    /** Step 7 start: no asks, the default goal IDLE, every flag off. */
    public void clear() {
        for (int i = 0; i < MAX_ASKS; i++) {
            askGoal[i] = null;
            askSource[i] = null;
        }
        askCount = 0;
        overflow = false;
        defaultGoal = Goal.IDLE;
        stopGoal = null;
        stopSource = null;
        parkGoal = null;
        ejectGoal = null;
        ejectSource = null;
        otherGoal = null;
        otherSource = null;
        holdFire = false;
        jamIndexer = false;
        jamFlywheel = false;
        reverseRoller = false;
        gentleReverse = false;
        fireAsked = false;
        fireMode = FireMode.AUTO_SCORE;
        presetStep = 0;
        presetReset = false;
        liftUpHold = false;
        shovel = ShovelAsk.NONE;
        sweepClearByDriver = false;
        mode = TeleOpMode.AUTO_SCORE;
        targetPick = NO_PICK;
        initConfirm = false;
        countEntry = NO_COUNT_ENTRY;
        parkedAtSpot = false;
    }

    /** The goal when nothing is asked (the mode's default: IDLE in INIT, HOLD with balls in TeleOp, MANUAL in MANUAL). */
    public void setDefault(Goal g) {
        defaultGoal = g == null ? Goal.IDLE : g;
    }

    public Goal defaultGoal() {
        return defaultGoal;
    }

    /** Asks for {@code g} from {@code s} this loop. Null arguments are ignored. No allocation. */
    public void ask(Goal g, Source s) {
        if (g == null || s == null) {
            return;
        }
        if (askCount >= MAX_ASKS) {
            overflow = true;
            return;
        }
        askGoal[askCount] = g;
        askSource[askCount] = s;
        askCount++;
        if (s.isStop()) {
            if (g.beats(stopGoal)) {
                stopGoal = g;
                stopSource = s;
            }
        } else if (s == Source.FORCED_PARK) {
            if (g.beats(parkGoal)) {
                parkGoal = g;
            }
        } else if (g.isEject()) {
            if (g.beats(ejectGoal)) {
                ejectGoal = g;
                ejectSource = s;
            }
        } else if (g.beats(otherGoal)) {
            otherGoal = g;
            otherSource = s;
        }
    }

    /** This loop's goal by the PORT-MAP.md 6.6 table (see the class comment). No allocation. */
    public Goal goal() {
        if (stopGoal != null) {
            return stopGoal;
        }
        if (parkGoal != null) {
            return ejectGoal != null && ejectGoal.beats(parkGoal) ? ejectGoal : parkGoal;
        }
        if (ejectGoal != null && ejectGoal.beats(otherGoal)) {
            return ejectGoal;
        }
        return otherGoal != null ? otherGoal : defaultGoal;
    }

    /** Who asked for {@link #goal}, or null when it is the default. */
    public Source goalSource() {
        if (stopGoal != null) {
            return stopSource;
        }
        if (parkGoal != null) {
            return ejectGoal != null && ejectGoal.beats(parkGoal) ? ejectSource : Source.FORCED_PARK;
        }
        if (ejectGoal != null && ejectGoal.beats(otherGoal)) {
            return ejectSource;
        }
        return otherGoal != null ? otherSource : null;
    }

    /** True when nothing was asked (or every ask was ignored), so {@link #goal} is the default. */
    public boolean goalIsDefault() {
        return stopGoal == null && parkGoal == null && ejectGoal == null && otherGoal == null;
    }

    /** A rule or fault stop is asked this loop (6.6 row 1). */
    public boolean stopAsked() {
        return stopGoal != null;
    }

    /** The forced park asked this loop (6.6 row 2: it owns the drive, the lift, and the shovel). */
    public boolean forcedParkActive() {
        return parkGoal != null;
    }

    /**
     * Fire is held this loop (6.6 rows 1 and 7): a stop, HOLD FIRE, any reverse hold, or a goal that holds fire (FLOWER,
     * EJECT, and PARK while driving; a robot parked by the forced park may fire from its spot).
     */
    public boolean fireHeld() {
        if (stopGoal != null || holdFire || jamIndexer || jamFlywheel || reverseRoller || gentleReverse) {
            return true;
        }
        Goal g = goal();
        return g.holdsFire && !(g == Goal.PARK && parkedAtSpot);
    }

    public int askCount() {
        return askCount;
    }

    public Goal askGoal(int i) {
        return i >= 0 && i < askCount ? askGoal[i] : null;
    }

    public Source askSource(int i) {
        return i >= 0 && i < askCount ? askSource[i] : null;
    }

    /** More than {@link #MAX_ASKS} asks came this loop (the extras were dropped). */
    public boolean overflowed() {
        return overflow;
    }

    /** Copies every field of {@code o} (asks replayed in order, so the tiers match). */
    public void copyFrom(Requests o) {
        clear();
        for (int i = 0; i < o.askCount; i++) {
            ask(o.askGoal[i], o.askSource[i]);
        }
        overflow = o.overflow;
        defaultGoal = o.defaultGoal;
        holdFire = o.holdFire;
        jamIndexer = o.jamIndexer;
        jamFlywheel = o.jamFlywheel;
        reverseRoller = o.reverseRoller;
        gentleReverse = o.gentleReverse;
        fireAsked = o.fireAsked;
        fireMode = o.fireMode;
        presetStep = o.presetStep;
        presetReset = o.presetReset;
        liftUpHold = o.liftUpHold;
        shovel = o.shovel;
        sweepClearByDriver = o.sweepClearByDriver;
        mode = o.mode;
        targetPick = o.targetPick;
        initConfirm = o.initConfirm;
        countEntry = o.countEntry;
        parkedAtSpot = o.parkedAtSpot;
    }

    /**
     * Writes the record, a fixed {@code 4 + 2 x MAX_ASKS + 20} bytes: the ask count and every ask slot (goal and source
     * ordinals, -1 when empty), the default goal, one flags int, the fire mode, the preset step, the shovel ask, the mode,
     * the pick, and the count entry.
     */
    public void write(LogRecord r) {
        r.putInt(askCount | (overflow ? 0x10000 : 0));
        for (int i = 0; i < MAX_ASKS; i++) {
            r.putEnum(i < askCount ? askGoal[i] : null);
            r.putEnum(i < askCount ? askSource[i] : null);
        }
        r.putEnum(defaultGoal);
        int flags = (holdFire ? 1 : 0) | (jamIndexer ? 2 : 0) | (jamFlywheel ? 4 : 0) | (reverseRoller ? 8 : 0)
                | (gentleReverse ? 16 : 0) | (fireAsked ? 32 : 0) | (presetReset ? 64 : 0) | (liftUpHold ? 128 : 0)
                | (sweepClearByDriver ? 256 : 0) | (initConfirm ? 512 : 0) | (parkedAtSpot ? 1024 : 0);
        r.putInt(flags);
        r.putEnum(fireMode);
        r.putInt(presetStep);
        r.putEnum(shovel);
        r.putEnum(mode);
        r.putInt(targetPick);
        r.putInt(countEntry);
    }

    /** Reads what {@link #write} wrote; the asks are replayed through {@link #ask}, so {@link #goal} matches. */
    public void read(LogRecord r) {
        clear();
        int head = r.getInt();
        int n = Math.max(0, Math.min(MAX_ASKS, head & 0xFFFF));
        boolean over = (head & 0x10000) != 0;
        for (int i = 0; i < MAX_ASKS; i++) {
            int g = r.getByte();
            int s = r.getByte();
            if (i < n && g >= 0 && g < GOALS.length && s >= 0) {
                ask(GOALS[g], Source.of(s));
            }
        }
        overflow = over;
        defaultGoal = Goal.of(r.getByte());
        int flags = r.getInt();
        holdFire = (flags & 1) != 0;
        jamIndexer = (flags & 2) != 0;
        jamFlywheel = (flags & 4) != 0;
        reverseRoller = (flags & 8) != 0;
        gentleReverse = (flags & 16) != 0;
        fireAsked = (flags & 32) != 0;
        presetReset = (flags & 64) != 0;
        liftUpHold = (flags & 128) != 0;
        sweepClearByDriver = (flags & 256) != 0;
        initConfirm = (flags & 512) != 0;
        parkedAtSpot = (flags & 1024) != 0;
        FireMode fm = r.getEnum(FIRE_MODES);
        fireMode = fm == null ? FireMode.AUTO_SCORE : fm;
        presetStep = r.getInt();
        shovel = ShovelAsk.of(r.getByte());
        mode = TeleOpMode.of(r.getByte());
        targetPick = r.getInt();
        countEntry = r.getInt();
    }
}
