package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;

/**
 * The shovel poses, in the order of the generated {@link ClearanceMap.Shovel}. FLOWER only: no pose reaches the tiles
 * to pick up a ball.
 */
public enum ShovelPose {
    /** Folded over the intake (alpha 180): the mouth is open. */
    STOW,
    /** Closes the mouth (alpha 29). Never while docked. */
    GATE,
    /** Anywhere on the swing to INSERT. */
    SWEEP,
    /** Docked on its shoes (alpha 0). */
    INSERT,
    /** Tilted up from INSERT. */
    DRAIN;

    private static final ShovelPose[] VALUES = values();
    private static final ClearanceMap.Shovel[] CLEARANCE = ClearanceMap.Shovel.values();

    /** Null only if the generated map lost a pose; the clamp then refuses. */
    public ClearanceMap.Shovel clearance() {
        return ordinal() < CLEARANCE.length ? CLEARANCE[ordinal()] : null;
    }

    /** The pose of a logged ordinal; STOW for a bad one. */
    public static ShovelPose of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : STOW;
    }

    public boolean liftMayMove() {
        return this == STOW || this == GATE;
    }

    /** Out: no feed, the lift down, and the re-home waits. */
    public boolean isOut() {
        return this == SWEEP || this == INSERT || this == DRAIN;
    }
}
