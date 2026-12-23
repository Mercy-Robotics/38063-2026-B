package org.firstinspires.ftc.teamcode.world;

/** What a robot track is. The order is the log order: append only. */
public enum TrackKind {
    PARTNER,
    OPPONENT,
    UNKNOWN;

    private static final TrackKind[] VALUES = values();

    /** The kind of a logged ordinal, or {@link #UNKNOWN} for a bad one. */
    public static TrackKind of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : UNKNOWN;
    }
}
