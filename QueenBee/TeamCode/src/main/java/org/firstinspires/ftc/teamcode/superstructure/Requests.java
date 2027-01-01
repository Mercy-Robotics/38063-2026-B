package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

/**
 * This loop's asks: step 7 fills it, steps 9 and 10 read it, and it is cleared every loop.
 * Goal priority ({@link #goal}): a RULE or FAULT stop; the forced park, except that the reverse holds still work; then
 * the highest {@link Goal#rank}; then the mode's default goal.
 */
public final class Requests {
    /** Logged by ordinal: append only. */
    public enum Source {
        DRIVER,
        ASSIST,
        AUTO,
        /** The TeleOp forced park, from its takeover to 0:00. */
        FORCED_PARK,
        RULE,
        FAULT;

        private static final Source[] VALUES = values();

        public static Source of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : DRIVER;
        }

        public boolean isStop() {
            return this == RULE || this == FAULT;
        }
    }

    /** Logged by ordinal: append only. */
    public enum ShovelAsk {
        /** The shovel keeps its default pose (STOW, or GATE with balls aboard). */
        NONE,
        FLOWER_PULL,
        /** MANUAL mode's shovel by hand; the same gates apply. */
        MANUAL_HAND,
        /** Out at INSERT beside a FLOWER under SCORE: before a pull, or still docked after one. AUTO only. */
        READY,
        /** A pull that fires its balls from the dock while they drain, under SCORE. AUTO only. */
        PULL_AND_SHOOT;

        private static final ShovelAsk[] VALUES = values();

        public static ShovelAsk of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : NONE;
        }
    }

    /** Further asks are dropped, and {@link #overflowed} is set. */
    public static final int MAX_ASKS = 16;
    /** The driver entered no count. */
    public static final int NO_COUNT_ENTRY = -1;
    public static final int NO_PICK = -1;

    private static final Goal[] GOALS = Goal.values();
    private static final FireMode[] FIRE_MODES = FireMode.values();

    private final Goal[] askGoal = new Goal[MAX_ASKS];
    private final Source[] askSource = new Source[MAX_ASKS];
    private int askCount;
    private boolean overflow;
    private Goal defaultGoal = Goal.IDLE;

    private Goal stopGoal;
    private Source stopSource;
    private Goal parkGoal;
    private Goal ejectGoal;
    private Source ejectSource;
    private Goal otherGoal;
    private Source otherSource;

    /** No auto-fire, and RT is vetoed. */
    public boolean holdFire;
    public boolean jamIndexer;
    public boolean jamFlywheel;
    public boolean reverseRoller;
    public boolean gentleReverse;

    public boolean fireAsked;
    public FireMode fireMode = FireMode.AUTO_SCORE;

    /** +1 one preset farther, -1 one nearer, 0 none. */
    public int presetStep;
    public boolean presetReset;
    public boolean liftUpHold;
    /** AUTO's ask: the volley goes from the low height, without the wait for the rise. */
    public boolean liftLow;
    /**
     * The scoring spot a planned drive is on its way to: the wheels, hood, and lift get ready for it. {@code aheadS} is the
     * time to get there. Not logged: replay works it out again.
     */
    public boolean ahead;
    public double aheadXM;
    public double aheadYM;
    public double aheadHeadingRad;
    public double aheadS;
    /** AUTO took these balls where only our NECTAR lies: one the color sensor could not type is a NECTAR. */
    public boolean ownNectar;

    public ShovelAsk shovel = ShovelAsk.NONE;
    /** The driver's LT hold stands for "no loose ball in the sweep". */
    public boolean sweepClearByDriver;
    /** No webcam frame for long: a FLOWER pull first drives up to the FLOWER to prove the shovel's spot empty. Not logged. */
    public boolean webcamDead;
    public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
    /** An index into {@code TargetPicker}'s list, or {@link #NO_PICK}. */
    public int targetPick = NO_PICK;
    /** The INIT confirm: store the turret zero on its stop and arm the gyro zero. */
    public boolean initConfirm;
    /** 0 to 4, or {@link #NO_COUNT_ENTRY}. */
    public int countEntry = NO_COUNT_ENTRY;
    /** At rest on the forced-park spot: PARK no longer holds fire. */
    public boolean parkedAtSpot;

    public Requests() {
        clear();
    }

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
        liftLow = false;
        ahead = false;
        ownNectar = false;
        shovel = ShovelAsk.NONE;
        sweepClearByDriver = false;
        webcamDead = false;
        mode = TeleOpMode.AUTO_SCORE;
        targetPick = NO_PICK;
        initConfirm = false;
        countEntry = NO_COUNT_ENTRY;
        parkedAtSpot = false;
    }

    public void setDefault(Goal g) {
        defaultGoal = g == null ? Goal.IDLE : g;
    }

    public Goal defaultGoal() {
        return defaultGoal;
    }

    /** Null arguments are ignored. */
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

    /** This loop's goal by the priority in the class comment. */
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

    /** Null when the goal is the default. */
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

    public boolean goalIsDefault() {
        return stopGoal == null && parkGoal == null && ejectGoal == null && otherGoal == null;
    }

    public boolean stopAsked() {
        return stopGoal != null;
    }

    /** It then owns the drive, the lift, and the shovel. */
    public boolean forcedParkActive() {
        return parkGoal != null;
    }

    /** A stop, HOLD FIRE, a reverse hold, or a goal that holds fire (except a robot parked by the forced park). */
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

    public boolean overflowed() {
        return overflow;
    }

    public void write(LogRecord r) {
        r.putInt(askCount | (overflow ? 0x10000 : 0));
        for (int i = 0; i < MAX_ASKS; i++) {
            r.putEnum(i < askCount ? askGoal[i] : null);
            r.putEnum(i < askCount ? askSource[i] : null);
        }
        r.putEnum(defaultGoal);
        int flags = (holdFire ? 1 : 0) | (jamIndexer ? 2 : 0) | (jamFlywheel ? 4 : 0) | (reverseRoller ? 8 : 0)
                | (gentleReverse ? 16 : 0) | (fireAsked ? 32 : 0) | (presetReset ? 64 : 0) | (liftUpHold ? 128 : 0)
                | (sweepClearByDriver ? 256 : 0) | (initConfirm ? 512 : 0) | (parkedAtSpot ? 1024 : 0)
                | (liftLow ? 2048 : 0) | (ownNectar ? 4096 : 0);
        r.putInt(flags);
        r.putEnum(fireMode);
        r.putInt(presetStep);
        r.putEnum(shovel);
        r.putEnum(mode);
        r.putInt(targetPick);
        r.putInt(countEntry);
    }

    /** Reads what {@link #write} wrote; replaying the asks gives the same {@link #goal}. */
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
        liftLow = (flags & 2048) != 0;
        ownNectar = (flags & 4096) != 0;
        FireMode fm = r.getEnum(FIRE_MODES);
        fireMode = fm == null ? FireMode.AUTO_SCORE : fm;
        presetStep = r.getInt();
        shovel = ShovelAsk.of(r.getByte());
        mode = TeleOpMode.of(r.getByte());
        targetPick = r.getInt();
        countEntry = r.getInt();
    }
}
