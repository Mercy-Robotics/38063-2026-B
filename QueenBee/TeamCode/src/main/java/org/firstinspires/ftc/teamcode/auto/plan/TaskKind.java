package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * Task kinds (AUTO-PLANNER.md 6; AUTONOMY.md 6.1 and 6.2). LEAVE is a hard end rule, not a task. Contract file: only
 * the integrator changes it. Code order is the log order: append only.
 */
public enum TaskKind {
    /** Fire {@code n} held balls at the up CELL from a spot or a lane (also on the move into PARK). */
    SHOOT,
    /** The GARDEN line against the audience wall (wall sweep or the corner routine). */
    COLLECT_GARDEN,
    /** A spill cluster under a tipped CELL. */
    COLLECT_SPILL,
    /** A ball group the webcam sees. */
    COLLECT_SEEN,
    /** A lane of balls along a wall: the P6 partner drop or a spill row. */
    COLLECT_LANE,
    /** Own NECTAR from the LOADING ZONE (TeleOp only). */
    COLLECT_LOADING_ZONE,
    /** A FLOWER stack, empty robot only (G407, G418). */
    FLOWER_PULL,
    /** The endgame NECTAR lob into a FLOWER (TeleOp, last 60 s, G410). */
    FLOWER_NECTAR,
    /** Wait at a spot for the other CELL while a TIP is pending. */
    WAIT_FOR_TIP,
    PARK,
    /** Drive where the tags give a fix. */
    RELOCALIZE,
    /** Mode 2 only. */
    HIDE,
    /** Turn the camera over a region worth looking at (TeleOp, active perception). */
    SCAN,
    /** Wait at a safe spot while a robot clears a lane. */
    YIELD;

    private static final TaskKind[] VALUES = values();

    /** The kind of a logged ordinal, or {@link #PARK} for a bad one. No allocation. */
    public static TaskKind of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : PARK;
    }
}
