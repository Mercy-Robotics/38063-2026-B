package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.nav.BlockMap;
import org.firstinspires.ftc.teamcode.nav.LegGraph;
import org.firstinspires.ftc.teamcode.nav.LegLibrary;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The autonomous TeleOp's wiring (AUTONOMY.md 9): {@code RobotFactory.teleopHooks} calls it last. It attaches the world
 * step and, for a TeleOp program:
 * <ul>
 *   <li>the {@link RuleAvoider} on {@code TeleOpDrive}'s machine-made commands (the forced park until PARKED, the
 *   assists, the autonomy; never the sticks), reading the world step's robot tracks; {@code TeleOpDrive} applies it in
 *   the AUTONOMOUS mode only;</li>
 *   <li>the {@link PathService} on the hooks' compute worker (the robot's threaded worker; with none, every path
 *   answers with the cached leg until the integrator binds one: {@code PathService.bindWorker});</li>
 *   <li>the {@link NavDriveStep} as {@code TeleOpDrive}'s external command;</li>
 *   <li>the leg graphs ({@link LegGraph}, one per alliance) as the planner's {@code LegTimes};</li>
 *   <li>{@link AutonomousTeleOp} as the request source (it runs {@code DriverIntent} first), with the
 *   {@link RulePlanner} and {@link BasicTaskExecution} until lane A's planner and executor are passed to
 *   {@link #attach(RobotHooks, TuningShadow, WorldStep, TaskPlanner, TaskExecution)}.</li>
 * </ul>
 * Setup only (allocates).
 */
public final class AutonomyWiring {
    private AutonomyWiring() {
    }

    /** The parts made for one TeleOp program (tests, telemetry, and the integrator's worker binding). */
    public static final class Parts {
        public final AutonomousTeleOp autonomy;
        public final RuleAvoider avoider;
        public final PathService paths;
        public final NavDriveStep nav;
        public final LegGraph legsRed;
        public final LegGraph legsBlue;
        public final RulePlanner rules;

        Parts(AutonomousTeleOp autonomy, RuleAvoider avoider, PathService paths, NavDriveStep nav, LegGraph legsRed,
              LegGraph legsBlue, RulePlanner rules) {
            this.autonomy = autonomy;
            this.avoider = avoider;
            this.paths = paths;
            this.nav = nav;
            this.legsRed = legsRed;
            this.legsBlue = legsBlue;
            this.rules = rules;
        }

        /** The leg graph of an alliance. */
        public LegGraph legs(Alliance a) {
            return a == Alliance.BLUE ? legsBlue : legsRed;
        }
    }

    /** The default wiring: the rule planner and the basic task runner. */
    public static RobotHooks attach(RobotHooks hooks, TuningShadow view, WorldStep world) {
        return attach(hooks, view, world, null, null);
    }

    /**
     * The wiring with lane A's planner ({@code primary}, null: the rule planner only) and executor ({@code exec}, null:
     * {@link BasicTaskExecution}).
     */
    public static RobotHooks attach(RobotHooks hooks, TuningShadow view, WorldStep world, TaskPlanner primary,
                                    TaskExecution exec) {
        WorldStep w = world != null ? world : WorldStep.NONE;
        TeleOpProgram program = hooks.teleop;
        if (program == null) {
            return hooks.withWorld(w);
        }
        Parts p = build(view, program, w, hooks.worker, primary, exec);
        return hooks.withRequests(p.autonomy).withWorld(w);
    }

    /** Builds the parts for {@code program} and wires the avoider and the external command into its drive. */
    public static Parts build(TuningView view, TeleOpProgram program, WorldStep world, ComputeWorker worker,
                              TaskPlanner primary, TaskExecution exec) {
        RuleAvoider avoider = new RuleAvoider(view);
        program.drive().setAvoidance(avoider, world);
        PathService paths = new PathService(view);
        paths.bindWorker(worker);
        NavDriveStep nav = new NavDriveStep(view, paths);
        program.drive().setExternal(nav);
        double grow = StaticKeepOuts.hiveGrowM(marginOf(view));
        LegGraph.Profile profile = new LegGraph.Profile(view);
        LegGraph red = new LegGraph(LegLibrary.build(Alliance.RED, grow, profile), new BlockMap(LegLibrary.NODES),
                profile);
        LegGraph blue = new LegGraph(LegLibrary.build(Alliance.BLUE, grow, profile), new BlockMap(LegLibrary.NODES),
                profile);
        RulePlanner rules = new RulePlanner(red, new ShotSpots(view));
        AutonomousTeleOp autonomy = new AutonomousTeleOp(view, program.intent(), program.drive(), world, primary, rules,
                exec != null ? exec : new BasicTaskExecution(), nav);
        return new Parts(autonomy, avoider, paths, nav, red, blue, rules);
    }

    private static double marginOf(TuningView view) {
        int s = view == null ? -1 : view.slotOf("Avoid.HIVE_MARGIN_M", 0);
        return s >= 0 ? view.getDouble(s) : StaticKeepOuts.DEFAULT_HIVE_MARGIN_M;
    }
}
