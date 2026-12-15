package org.firstinspires.ftc.teamcode.localization;

/**
 * The robot's tilt from its level reference (LOCALIZATION.md 6.5, {@code TiltWatch}; championship L3 and 9.8). A missing
 * or silent IMU is never {@link #LEVEL}: it is {@link #TILT_UNKNOWN}, which fails closed (treated as fully tilted).
 */
public enum TiltState {
    /** Tilt under {@code TILT_OFF_DEG} for the hold time. */
    LEVEL,
    /** Tilt over {@code TILT_ON_DEG}. */
    TILTED,
    /** During a burst, no fresh IMU sample for 0.5 s, or a burst requested with no IMU. */
    TILT_UNKNOWN;

    /** True when tag frames and wall readings must treat the robot as tilted (TILTED or TILT_UNKNOWN). */
    public boolean notLevel() {
        return this != LEVEL;
    }
}
