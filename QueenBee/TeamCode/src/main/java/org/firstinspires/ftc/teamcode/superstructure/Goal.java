package org.firstinspires.ftc.teamcode.superstructure;

/**
 * What the drivers or an AUTO task ask the superstructure for: one goal per loop. A released hold falls back to the
 * mode's default goal. The ordinal is logged: append only.
 */
public enum Goal {
    /** Everything safe; a zeroed turret holds where it stands. */
    IDLE(0, false),
    /** Intake and index until 4 are held (G407). */
    COLLECT(40, false),
    /** Balls staged, aim tracking, wheel pre-spinning. The TeleOp default with balls aboard. */
    HOLD(10, false),
    /** Aim, then one ball per passing gate check. */
    SCORE(70, false),
    /** The FLOWER pull (empty robot only). */
    FLOWER(50, true),
    /** Lift down, shovel stowed, drive to the park spot. */
    PARK(60, true),
    /** Y: indexer backward. */
    EJECT_INDEXER(90, true),
    /** B: flywheel backward. */
    EJECT_FLYWHEEL(90, true),
    /** A: intake roller backward. */
    EJECT_ROLLER(85, true),
    /** X: roller and vectoring wheels backward, gently. */
    GENTLE_REVERSE(85, true),
    /** MANUAL mode's default: presets, with the interlocks still on. */
    MANUAL(20, false),
    /** Robot Check; never in a match OpMode. */
    CHECK(15, false);

    /** A higher rank wins inside one source tier. */
    public final int rank;
    public final boolean holdsFire;

    Goal(int rank, boolean holdsFire) {
        this.rank = rank;
        this.holdsFire = holdsFire;
    }

    private static final Goal[] VALUES = values();

    /** The goal of a logged ordinal; IDLE for a bad one. */
    public static Goal of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : IDLE;
    }

    /** The four reverse holds. They never drive, so they also work under the forced park. */
    public boolean isEject() {
        return this == EJECT_INDEXER || this == EJECT_FLYWHEEL || this == EJECT_ROLLER || this == GENTLE_REVERSE;
    }

    /** A tie keeps the earlier ask. */
    public boolean beats(Goal o) {
        return o == null || rank > o.rank;
    }
}
