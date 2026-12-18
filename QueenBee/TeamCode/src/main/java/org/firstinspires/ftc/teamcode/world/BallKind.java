package org.firstinspires.ftc.teamcode.world;

/**
 * A ball's kind as the world model sees it (AUTONOMY.md 4.1). Contract file: only the integrator changes it. Code order
 * is the log order: append only.
 */
public enum BallKind {
    POLLEN,
    NECTAR_RED,
    NECTAR_BLUE,
    UNKNOWN;

    private static final BallKind[] VALUES = values();

    /** The kind of a logged ordinal, or {@link #UNKNOWN} for a bad one. No allocation. */
    public static BallKind of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : UNKNOWN;
    }
}
