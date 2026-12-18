package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * Builds the world step for a robot (AUTONOMY.md 3; lane B owns this file). {@code RobotFactory} calls it once at setup
 * and hands the same {@link WorldStep} to {@code RobotHooks.world}, the AUTO wiring, and the autonomy wiring. Setup only
 * (allocates).
 */
public final class WorldWiring {
    private WorldWiring() {
    }

    /** The world step on the tuning view {@code view} (null: defaults). */
    public static WorldStep create(TuningView view) {
        int slot = view != null ? view.slotOf("World.PARTNER_PRESET", 0) : -1;
        PartnerPreset p = slot >= 0 ? PartnerPreset.of(view.getInt(slot)) : PartnerPreset.P0_UNKNOWN;
        return new WorldModel(p);
    }
}
