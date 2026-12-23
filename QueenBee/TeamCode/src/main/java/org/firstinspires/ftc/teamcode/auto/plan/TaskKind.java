package org.firstinspires.ftc.teamcode.auto.plan;

/** Task kinds. Logged by ordinal: append only. */
public enum TaskKind {
    /** Fire held balls at the up CELL from a spot, a lane, or on the way into PARK. */
    SHOOT,
    /** The GARDEN line along the audience wall. */
    COLLECT_GARDEN,
    /** A spill cluster under a tipped CELL. */
    COLLECT_SPILL,
    /** A ball the webcam sees. */
    COLLECT_SEEN,
    /** A lane of balls: the P6 partner drop or a spill row. */
    COLLECT_LANE,
    /** Own NECTAR from the LOADING ZONE (TeleOp only). */
    COLLECT_LOADING_ZONE,
    /** A FLOWER stack, empty robot only (G407, G418). */
    FLOWER_PULL,
    /** The endgame NECTAR lob into a FLOWER (last 60 s, G410). */
    FLOWER_NECTAR,
    /** Wait for the other CELL while a TIP is pending. */
    WAIT_FOR_TIP,
    PARK,
    /** Drive where the tags give a fix. */
    RELOCALIZE,
    /** Mode 2 only. */
    HIDE,
    /** Turn the camera over a region worth looking at (TeleOp). */
    SCAN,
    /** Wait while a robot clears a lane. */
    YIELD
}
