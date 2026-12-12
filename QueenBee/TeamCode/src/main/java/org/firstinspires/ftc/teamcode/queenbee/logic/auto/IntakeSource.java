package org.firstinspires.ftc.teamcode.queenbee.logic.auto;

/** Where an INTAKE step takes balls from. */
public enum IntakeSource {
    /** The own GARDEN strip, corner POLLEN included (corner routine: side on the side wall, drive in to a stall). */
    GARDEN,
    /** Loose balls on the floor. */
    FLOOR,
    /** Balls spilled by a tipped HIVE CELL (own NECTAR only, G408). */
    SPILL,
    /** Own NECTAR from the human player in the LOADING ZONE. */
    LOADING_ZONE
}
