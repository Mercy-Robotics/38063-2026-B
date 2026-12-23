package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.TuningView;

/** Builds the world step for a robot. */
public final class WorldWiring {
    private WorldWiring() {
    }

    /** The world step on the tuning view {@code view} (null: defaults). */
    public static WorldStep create(TuningView view) {
        return new WorldModel(view);
    }
}
