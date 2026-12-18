package org.firstinspires.ftc.teamcode.world;

/**
 * What a robot track is (AUTONOMY.md 4.2): ROBOT SIGN color, priors, and the partner preset decide it. Contract file:
 * only the integrator changes it. Code order is the log order: append only.
 */
public enum TrackKind {
    PARTNER,
    OPPONENT,
    UNKNOWN;

    private static final TrackKind[] VALUES = values();

    /** The kind of a logged ordinal, or {@link #UNKNOWN} for a bad one. No allocation. */
    public static TrackKind of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : UNKNOWN;
    }
}
