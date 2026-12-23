package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.nav.LegGraph;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * Wires the autonomous TeleOp: the world step, the avoidance filter on the machine-made drive commands (never the
 * sticks), the path service on the compute worker, and {@link AutonomousTeleOp} as the request source. Setup only.
 */
public final class AutonomyWiring {
    private AutonomyWiring() {
    }

    /** With the rule planner and the basic task runner. */
    public static RobotHooks attach(RobotHooks hooks, TuningShadow view, WorldStep world) {
        return attach(hooks, view, world, null, null);
    }

    /** {@code primary}: null for the rule planner only; {@code exec}: null for {@link BasicTaskExecution}. */
    public static RobotHooks attach(RobotHooks hooks, TuningShadow view, WorldStep world, TaskPlanner primary,
                                    TaskExecution exec) {
        WorldStep w = world != null ? world : WorldStep.NONE;
        TeleOpProgram program = hooks.teleop;
        if (program == null) {
            return hooks.withWorld(w);
        }
        program.drive().setAvoidance(new RuleAvoider(), w);
        PathService paths = new PathService();
        paths.bindWorker(hooks.worker);
        NavDriveStep nav = new NavDriveStep(view, paths);
        program.drive().setExternal(nav);
        RulePlanner rules = new RulePlanner(new LegGraph(view), new ShotSpots());
        AutonomousTeleOp autonomy = new AutonomousTeleOp(program.intent(), program.drive(), w, primary, rules,
                exec != null ? exec : new BasicTaskExecution(), nav);
        return hooks.withRequests(autonomy).withWorld(w);
    }
}
