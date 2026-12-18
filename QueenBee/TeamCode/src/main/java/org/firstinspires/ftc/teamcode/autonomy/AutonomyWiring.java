package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The autonomous TeleOp's wiring (AUTONOMY.md 9; lane C owns this file): attaches the world step and, when lane C lands,
 * the AUTONOMOUS mode's request source, the navigation drive step with the avoidance filter, and the planner on the
 * TeleOp horizon. {@code RobotFactory.teleopHooks} calls it last. SKELETON: it only attaches the world step. Setup only
 * (allocates).
 */
public final class AutonomyWiring {
    private AutonomyWiring() {
    }

    public static RobotHooks attach(RobotHooks hooks, TuningShadow view, WorldStep world) {
        return hooks.withWorld(world);
    }
}
