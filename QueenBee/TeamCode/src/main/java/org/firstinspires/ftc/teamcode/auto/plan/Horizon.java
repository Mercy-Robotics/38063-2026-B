package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * What a plan optimizes (AUTONOMY.md 6): the 30 s AUTO (always parked by the end, AUTO-PLANNER.md 12), the rolling
 * TeleOp window (points per second), or the last 30 s of TeleOp (the risk-aware endgame policy, decision DEC-12, with
 * the forced park's start as a hard end). Contract file: only the integrator changes it. Append only.
 */
public enum Horizon {
    AUTO,
    TELEOP,
    ENDGAME;

    private static final Horizon[] VALUES = values();

    /** The horizon of a logged ordinal, or {@link #AUTO} for a bad one. No allocation. */
    public static Horizon of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : AUTO;
    }
}
