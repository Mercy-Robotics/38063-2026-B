package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.shot.FireMode;

/**
 * The TeleOp modes (ARCHITECTURE.md 12; PORT-MAP.md 6.2; AUTONOMY.md 9): picked in INIT by a 1 s hold (default
 * {@link #AUTO_SCORE}), and the right stick press held 1 s switches to {@link #MANUAL} and back (P2). Code order is the
 * log order: append only.
 */
public enum TeleOpMode {
    /** The robot fires on its own when the fire gate passes (preferred). */
    AUTO_SCORE,
    /** Same tracking; the driver fires with RT (fallback). */
    AIM_ASSIST,
    /** Presets, the StarterBot Manual TeleOp layout, interlocks on (backup). */
    MANUAL,
    /**
     * The robot drives, collects, scores, and parks on its own (AUTONOMY.md 9; decision AU-1): picked in INIT only when
     * {@code Autonomy.ENABLED}; a hard stick push takes the drive at once and sticks idle for
     * {@code Autonomy.RESUME_IDLE_S} hand it back; every assist hold, the forced park, and the rule stops win over it.
     */
    AUTONOMOUS;

    private static final TeleOpMode[] VALUES = values();

    /** The mode of a logged ordinal, or {@link #AUTO_SCORE} for a bad one. No allocation. */
    public static TeleOpMode of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : AUTO_SCORE;
    }

    /** The fire gate's mode for this TeleOp mode's main fire button (the D-pad up hand shot is {@link FireMode#HAND_SHOT}). */
    public FireMode fireMode() {
        switch (this) {
            case AIM_ASSIST:
                return FireMode.AIM_ASSIST;
            case MANUAL:
                return FireMode.MANUAL;
            default:
                return FireMode.AUTO_SCORE;
        }
    }
}
