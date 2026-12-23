package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.shot.FireMode;

/** Code order is the log order: append only. */
public enum TeleOpMode {
    /** The robot fires on its own when the fire gate passes. */
    AUTO_SCORE,
    /** The same tracking, but the driver fires. */
    AIM_ASSIST,
    /** Presets, with the interlocks on: the backup. */
    MANUAL,
    /**
     * The robot drives, collects, scores, and parks on its own. A hard stick push takes the drive, and idle sticks hand
     * it back.
     */
    AUTONOMOUS;

    private static final TeleOpMode[] VALUES = values();

    /** AUTO_SCORE for a bad ordinal. */
    public static TeleOpMode of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : AUTO_SCORE;
    }

    /** The fire gate's mode for this mode's main fire button. */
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
