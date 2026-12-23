package org.firstinspires.ftc.teamcode.localization;

/** The robot's tilt from its level reference. */
public enum TiltState {
    LEVEL,
    TILTED,
    /** The IMU is missing or silent during a burst; treated as fully tilted. */
    TILT_UNKNOWN
}
