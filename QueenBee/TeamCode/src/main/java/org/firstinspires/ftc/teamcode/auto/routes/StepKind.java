package org.firstinspires.ftc.teamcode.auto.routes;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The kinds of step a Queen Bee AUTO route is made of. Ported from the team 38063 route library (logic/routes/StepKind) and
 * extended for Queen Bee's mechanisms (FLOWER tool, lift).
 */
@PortedFrom("skeleton:logic/auto/StepKind.java")
public enum StepKind {
    /** Where the robot is placed before the match (G304). Exactly one, always first. */
    START,
    /** Drive to a pose. */
    DRIVE,
    /** Take balls: GARDEN (corner POLLEN included), floor, spill, or LOADING ZONE. Never past 4 (G407). */
    INTAKE,
    /** Park once at a FLOWER and pull its POLLEN (FLOWER depollinating, G418). */
    FLOWER,
    /** Fire a volley at the up CELL (NECTAR waits for flywheel recovery). */
    SHOOT,
    /** Lift up or down (only while still). */
    LIFT,
    /** Do nothing for a while. */
    WAIT,
    /** Stand still until the HIVE CELL has tipped (partner's tip), up to a timeout. */
    WAIT_FOR_TIP,
    /** Finish partly inside the own LOADING ZONE (AUTO PARK). */
    PARK
}
