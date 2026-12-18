package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The element-aware AUTO's wiring (AUTONOMY.md 3; lane A owns this file): the AUTO request source (the task executor
 * over the planner), its drive step, the superstructure, and the world step. {@code RobotFactory.auto} calls it. SKELETON:
 * it only attaches the world step; lane A adds the rest. Setup only (allocates).
 */
public final class AutoWiring {
    private AutoWiring() {
    }

    /** The AUTO hooks over {@code base} with {@code world} at step 6. {@code parts} may be null (no health lines). */
    public static RobotHooks hooks(Parts parts, KineticPort kinetic, RobotHooks base, WorldStep world) {
        RobotHooks b = base != null ? base : new RobotHooks();
        return b.withWorld(world);
    }
}
