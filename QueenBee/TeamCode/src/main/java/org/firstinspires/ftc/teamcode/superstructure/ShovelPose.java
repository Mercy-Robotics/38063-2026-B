package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;

/**
 * The shovel v2 poses on the clearance-map axis (M5-PLAN.md 3.1 and G4; SHOVEL-SPEC-v2 section 5, provisional
 * [VERIFY SHOVEL-v2]). FLOWER only, never a floor scoop: no floor pose exists. The order is the generated
 * {@link ClearanceMap.Shovel} order ({@code ClearanceMapClosedTest} keeps them equal), so {@link #clearance} is a lookup.
 * The bail angles of each pose live in {@code QbTuning.Shovel}.
 */
public enum ShovelPose {
    /** Upside down over the intake on its pads (alpha 180): the mouth is open. */
    STOW,
    /** The ball gate (alpha 29, the visor's old job): the mouth closed. Never while docked. */
    GATE,
    /** Anywhere on the swing between STOW or GATE and INSERT (the deploy sweep over the front face). */
    SWEEP,
    /** Docked on its shoes (alpha 0). */
    INSERT,
    /** Tilted from the INSERT reference to the stored DRAIN angle (the staged drain). */
    DRAIN;

    private static final ShovelPose[] VALUES = values();
    private static final ClearanceMap.Shovel[] CLEARANCE = ClearanceMap.Shovel.values();

    /** The clearance-map cell axis value of this pose (null only if the generated map lost a pose: fails closed). */
    public ClearanceMap.Shovel clearance() {
        return ordinal() < CLEARANCE.length ? CLEARANCE[ordinal()] : null;
    }

    /** The pose of a logged ordinal, or {@link #STOW} for a bad one. No allocation. */
    public static ShovelPose of(int ordinal) {
        return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : STOW;
    }

    /** The lift may move (M5-PLAN.md 5.3: only with STOW or GATE). */
    public boolean liftMayMove() {
        return this == STOW || this == GATE;
    }

    /** Out of STOW and GATE: no feed, lift down (CI-1), re-home waits (G20, G21). */
    public boolean isOut() {
        return this == SWEEP || this == INSERT || this == DRAIN;
    }
}
