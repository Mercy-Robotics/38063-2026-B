package org.firstinspires.ftc.teamcode.world;

/** A FLOWER's POLLEN state as the world model believes it. The order is the log order: append only. */
public enum FlowerState {
    FULL,
    PARTIAL,
    RELEASED,
    /** Another robot may have pulled it since it was last seen. */
    UNKNOWN;
}
