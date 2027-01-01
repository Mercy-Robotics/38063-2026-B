package org.firstinspires.ftc.teamcode.sim;

/**
 * The drive, power, and turret values a run draws per seed, each from its own range. A run without one keeps the
 * older, kinder value; {@code SimWorld.Options.nominal()} drops all of them.
 */
public enum SimDraw {
    /** Tile grip. */
    GRIP,
    /** Strafing slower than driving forward (roller loss). */
    STRAFE,
    /** Unequal wheel load. */
    WHEEL_LOAD,
    /** Drive motors of unequal strength. */
    MOTORS,
    /** Servo current in the battery load. */
    SERVO_CURRENT,
    /** Battery and wiring resistance. */
    BATTERY_R,
    /** Hub brownout and the main fuse. */
    BROWNOUT,
    /** The turret servos' real speed, from their no-load speed less a load. */
    TURRET_SPEED,
    /** Two turret servos that differ. */
    TURRET_PAIR,
    /** Gear play, seen by the encoder's position and rate. */
    GEAR_PLAY
}
