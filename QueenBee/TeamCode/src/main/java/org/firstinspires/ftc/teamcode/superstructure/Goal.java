package org.firstinspires.ftc.teamcode.superstructure;

/**
 * What the drivers or an AUTO task ask the superstructure for, one per loop (ARCHITECTURE.md 10.1): goals, not buttons.
 * The button for each goal lives only in {@code config/Bindings} (PORT-MAP.md 6.2). Holds, not toggles: a released
 * hold falls back to the mode's default goal the same loop ({@link Requests#setDefault}).
 * <p>
 * {@link #rank} is the fixed goal order of PORT-MAP.md 6.6 row 3 (the StarterBot rule): the jam holds beat SCORE,
 * SCORE beats PARK, PARK beats FLOWER, FLOWER beats COLLECT. The reverse holds (A, X) work any time (row 5), so they
 * rank with the jam holds. The source tiers above the goal order (rule and fault stops, then the forced park) are
 * {@link Requests}'s. Code order is the log order: append only.
 */
public enum Goal {
    /** Everything safe; the turret holds where it stands if zeroed. The default in INIT and after faults. */
    IDLE(0, false),
    /** Intake and index until 4 held (G407), then HOLD. */
    COLLECT(40, false),
    /** Intake stopped, balls staged, aim tracks, flywheel pre-spins. The TeleOp default with balls aboard. */
    HOLD(10, false),
    /** Aim, then fire one ball per passing gate check (the fire request in {@link Requests} says how). */
    SCORE(70, false),
    /** The FLOWER pull: dock, shovel INSERT, DRAIN into the intake, back off (empty robot only; FLOWER only). */
    FLOWER(50, true),
    /** Lift down first, shovel stowed, drive to the park spot (assist or the forced park). */
    PARK(60, true),
    /** Y: indexer backward (a jam hold). */
    EJECT_INDEXER(90, true),
    /** B: flywheel backward (a jam hold; both rollers through the belt). */
    EJECT_FLYWHEEL(90, true),
    /** A: intake roller backward (a ball out of the mouth). */
    EJECT_ROLLER(85, true),
    /** X: roller and vectoring wheels backward at the gentle power (a pocket ball out). */
    GENTLE_REVERSE(85, true),
    /** TeleOp MANUAL mode: direct presets, interlocks still on (the MANUAL mode's default goal). */
    MANUAL(20, false),
    /** Robot Check: one step at a time, power clamped (never in a match OpMode). */
    CHECK(15, false);

    /** The goal order of PORT-MAP.md 6.6 row 3: a higher rank wins inside one source tier. */
    public final int rank;
    /** The goal holds fire (PORT-MAP.md 6.6 row 7: FLOWER, PARK while driving, and every EJECT). */
    public final boolean holdsFire;

    Goal(int rank, boolean holdsFire) {
        this.rank = rank;
        this.holdsFire = holdsFire;
    }

    private static final Goal[] VALUES = values();

    /** The goal of a logged ordinal, or {@link #IDLE} for a bad one. No allocation. */
    public static Goal of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : IDLE;
    }

    /** One of the four reverse holds (Y, B, A, X): they never drive, so they work under the forced park (6.6 row 2). */
    public boolean isEject() {
        return this == EJECT_INDEXER || this == EJECT_FLYWHEEL || this == EJECT_ROLLER || this == GENTLE_REVERSE;
    }

    /** A jam hold (Y or B): beats SCORE (6.6 row 3). */
    public boolean isJamHold() {
        return this == EJECT_INDEXER || this == EJECT_FLYWHEEL;
    }

    /** True when this goal beats {@code o} inside one source tier (a tie keeps the earlier ask). */
    public boolean beats(Goal o) {
        return o == null || rank > o.rank;
    }
}
