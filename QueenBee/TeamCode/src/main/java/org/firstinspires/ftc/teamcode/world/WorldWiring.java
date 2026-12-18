package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.HiveModel;

/**
 * Builds the world step for a robot (AUTONOMY.md 3; lane B owns this file). {@code RobotFactory} calls it once at setup
 * and hands the same {@link WorldStep} to {@code RobotHooks.world}, the AUTO wiring, and the autonomy wiring. Setup only
 * (allocates).
 */
public final class WorldWiring {
    private WorldWiring() {
    }

    /**
     * The world step on the tuning view {@code view} (null: defaults): the configured webcam, and the partner preset read
     * from {@code World.PARTNER_PRESET} through the view every loop (a change in INIT re-seeds the start priors).
     */
    public static WorldStep create(TuningView view) {
        return new WorldModel(view);
    }

    /**
     * Connects localization's HIVE tilt model (TIPs, up side, mid-tip) to {@code world} when it is a {@link WorldModel};
     * the robot's {@code localization().hives()} after the robot is built. Setup only.
     */
    public static void attachHives(WorldStep world, HiveModel hives) {
        if (world instanceof WorldModel) {
            ((WorldModel) world).attachHives(hives);
        }
    }
}
