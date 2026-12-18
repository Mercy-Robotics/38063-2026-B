package org.firstinspires.ftc.teamcode.world;

/**
 * A FLOWER's POLLEN state as the world model believes it (AUTONOMY.md 4.4): all four start FULL (4 POLLEN). Contract
 * file: only the integrator changes it. Code order is the log order: append only.
 */
public enum FlowerState {
    /** All 4 POLLEN believed still in it. */
    FULL,
    /** Some POLLEN pulled. */
    PARTIAL,
    /** No POLLEN left. */
    RELEASED,
    /** Not known (a partner or opponent may have pulled it, not seen since). */
    UNKNOWN;

    private static final FlowerState[] VALUES = values();

    /** The state of a logged ordinal, or {@link #UNKNOWN} for a bad one. No allocation. */
    public static FlowerState of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : UNKNOWN;
    }
}
