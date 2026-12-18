package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecutor;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerService;
import org.firstinspires.ftc.teamcode.auto.plan.TaskPlanner;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.autonomy.AutonomyWiring;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy;
import org.firstinspires.ftc.teamcode.sim.teleop.SimBindings;
import org.firstinspires.ftc.teamcode.sim.teleop.SimDriver;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.firstinspires.ftc.teamcode.sim.world.Cycler;
import org.firstinspires.ftc.teamcode.sim.world.Defender;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The autonomy sim runs (AUTONOMY.md 12.2): the TeleOp field of {@code Scenarios.teleopAutoScoreSolo} (both GARDENs,
 * the loose POLLEN, 2 preloaded, RED), the production TeleOp program with {@link AutonomyWiring}, the oracle
 * {@link TruthWorld}, an inline compute worker (the path jobs run at step 12), and optionally the {@link StaticBoxes}
 * robots. The AUTONOMOUS mode is picked in INIT by its 1 s hold with {@code Autonomy.ENABLED} on for the run.
 */
public final class AutonomySim {
    static final long DRIVER_SALT = 0x5D1F7E0BL;

    private AutonomySim() {
    }

    /**
     * Where the arena robots stand: none, a parked partner plus a patrolling defender on our half (static boxes), or
     * lane D's driving agents (a partner CYCLER on our half, an opponent CYCLER, and an opponent DEFENDER that parks at
     * our HIVE's audience face 40 s into TELEOP) with contact physics.
     */
    public enum Arena { NONE, PARTNER_AND_DEFENDER, AGENTS }

    /**
     * What decides and what it sees: lane C's rule planner on the oracle world (oracle perception: an upper bound),
     * lane A's planner and executor on the oracle world, lane A's planner and executor on lane B's world model fed by
     * the sim webcam (25 deg mount), or lane C's rule planner on that webcam world model: the stack
     * {@code RobotFactory.teleopHooks} ships ({@code AutonomyWiring.attach} on {@code WorldWiring.create}).
     */
    public enum Stack { RULES_TRUTH, PLANNER_TRUTH, PLANNER_WEBCAM, RULES_WEBCAM }

    /** The stack perceives through the sim webcam and lane B's world model (not the oracle). */
    public static boolean webcam(Stack s) {
        return s == Stack.PLANNER_WEBCAM || s == Stack.RULES_WEBCAM;
    }

    /** The stack decides with lane A's planner (not lane C's rule planner alone). */
    public static boolean planner(Stack s) {
        return s == Stack.PLANNER_TRUTH || s == Stack.PLANNER_WEBCAM;
    }

    /**
     * The planner stacks' task runner: lane A's {@code TaskExecutor} (true) or lane C's {@code BasicTaskExecution}
     * (false, the default: lane A's executor fails every TeleOp SHOOT, see AUTONOMY-BENCHMARK.md).
     */
    public static boolean EXECUTOR_LANE_A = false;

    /** The webcam mount pitch the full-stack runs use (deg down; the P1 decision). */
    public static final double WEBCAM_PITCH_DEG = 25.0;

    /** A run and its autonomy. */
    public static final class Run {
        public final TeleOpRun run;
        /** Null for the baseline. */
        public final AutonomousTeleOp autonomy;
        public final ContactJudge judge = new ContactJudge();
        /** The autonomous run's drive team (null for the baseline): {@link Autonomous#push} for the override check. */
        public Autonomous policy;

        Run(TeleOpRun run, AutonomousTeleOp autonomy) {
            this.run = run;
            this.autonomy = autonomy;
            run.perLoop(() -> judge.step(run.x(), run.y(), run.heading(), run.world.arena, run.sinceInitS(),
                    machine()));
        }

        /** A machine drive is in charge: an assist, the forced park, or the autonomy planning or running a task. */
        public boolean machine() {
            TeleOpProgram p = run.runner.robot.teleop();
            if (p.intent().assists().kind() != Assists.Kind.NONE || p.intent().forcedPark().active()) {
                return true;
            }
            return autonomy != null && (autonomy.state() == AutonomousTeleOp.State.RUNNING
                    || autonomy.state() == AutonomousTeleOp.State.PLANNING);
        }

        /** INIT, START, and PLAY to the end. */
        public Run play() {
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.playToEnd();
            return this;
        }

        public int made() {
            return run.balls.launcher().made;
        }

        public int points() {
            return run.balls.referee().points();
        }
    }

    /** An autonomous TeleOp run in INIT (call {@link #restore} after; it sets {@code Autonomy.ENABLED}). */
    public static Run autonomous(long seed, Arena arena, KineticPort kinetic) {
        return autonomous(seed, arena, kinetic, null, true);
    }

    /**
     * As {@link #autonomous(long, Arena, KineticPort)}, with steps 7 and 10 wrapped by {@code meter} (null: none) and
     * {@code Autonomy.ENABLED} set to {@code enabled} (off: the plain TeleOp program with the same wiring, the sticks
     * idle; the loop-budget baseline).
     */
    public static Run autonomous(long seed, Arena arena, KineticPort kinetic, StepMeter meter, boolean enabled) {
        return autonomous(seed, arena, kinetic, meter, enabled, Stack.RULES_TRUTH);
    }

    /** As above with the decision and perception {@code stack} chosen (the integration benchmark). */
    public static Run autonomous(long seed, Arena arena, KineticPort kinetic, StepMeter meter, boolean enabled,
                                 Stack stack) {
        matchShovelPlant();
        matchWallSensorPlant();
        QbTuning.Autonomy.ENABLED = enabled;
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(Bindings.OpMode.QB_TELEOP, view);
        Superstructure sup = new Superstructure(kinetic);
        TruthWorld truth = new TruthWorld();
        CameraModel camera = null;
        WorldStep world = truth;
        if (webcam(stack)) {
            camera = CameraModel.fromConfigAtPitch(view, Math.toRadians(WEBCAM_PITCH_DEG));
            world = new WorldModel(view, camera, PartnerPreset.P1_LEAVE_PARK);
        }
        // Robot binds an inline worker to the sim's loop clock (never the host's wall clock), so the path and plan jobs'
        // time limits, and so the run, are the same for a seed every time
        ComputeWorker worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
        TaskPlanner primary = null;
        TaskExecution exec = null;
        if (planner(stack)) {
            PlannerConfig cfg = PlannerConfig.from(view);
            primary = new PlannerService(worker, () -> 0L, cfg, new DetourLegTimes(LegTimes.STRAIGHT));
            exec = EXECUTOR_LANE_A ? new TaskExecutor(cfg) : null;
        }
        RobotHooks hooks = AutonomyWiring.attach(new RobotHooks().withWorker(worker).withTeleOp(program, view)
                .withSuperstructure(sup), view, world, primary, exec);
        AutonomousTeleOp autonomy = (AutonomousTeleOp) hooks.requests;
        if (meter != null) {
            hooks = hooks.withRequests(meter.requests(hooks.requests)).withDrive(meter.drive(hooks.drive));
        }
        SimWorld.Options o = Scenarios.teleopOptions(seed);
        Autonomous policy = new Autonomous();
        TeleOpRun run = build("teleop-autonomous-" + arena.name().toLowerCase(java.util.Locale.ROOT) + "-" + seed,
                seed, o, hooks, policy, 2, kinetic);
        truth.bind(run.world, Alliance.RED, o.redHiveAudUp);
        if (camera != null) {
            GeometricWebcam.on(run.world, camera, new GeometricWebcam.Options());
        }
        if (arena == Arena.AGENTS) {
            agents(run.world);
        }
        if (arena == Arena.PARTNER_AND_DEFENDER) {
            StaticBoxes boxes = new StaticBoxes();
            // the partner parked by the audience wall next to our GARDEN; a defender patrolling the lane between it and
            // the HIVE, across the audience score spots
            boxes.add(true, true, 1.10, 0.25, 0.0, null);
            boxes.add(false, false, 1.25, 0.75, 0.0, StaticBoxes.patrol(1.25, 0.75, 2.40, 0.75, 0.6, 3.0));
            run.world.arena = boxes;
        }
        Run out = new Run(run, autonomy);
        out.policy = policy;
        return out;
    }

    /**
     * Lane D's agents on {@code w} for a TELEOP-only run (match time 38 s now): a red partner CYCLER that shoots from
     * our audience side and parks at the rear end of our LOADING ZONE (partly in it, as the record partner did) 6 s
     * before the end, leaving the rest of the zone to us, the standard opponent CYCLER,
     * and the standard opponent DEFENDER (shadows our audience face from 40 s into TELEOP).
     */
    static org.firstinspires.ftc.teamcode.sim.world.Arena agents(SimWorld w) {
        org.firstinspires.ftc.teamcode.sim.world.Arena a = org.firstinspires.ftc.teamcode.sim.world.Arena.attach(w);
        a.teleopStartsNow();
        double s = FieldConfig.FIELD_SIZE_M;
        double end = org.firstinspires.ftc.teamcode.sim.world.Arena.MATCH_END_S;
        double start = org.firstinspires.ftc.teamcode.sim.world.Arena.TELEOP_START_S;
        a.add(true, true, 0.45, 3.2, 0.0, new Cycler(1.0, 1.0, 0.0, 0.25, 3.2, 0.0, start, end - 6.0));
        a.add(false, false, s - 0.6, s - 0.4, -0.5 * StrictMath.PI, new Cycler(s - 1.0, s - 1.0, StrictMath.PI,
                s - 0.25, s - 2.75, StrictMath.PI, start, end - 6.0));
        a.add(false, false, s - 1.4, s - 0.24, -0.5 * StrictMath.PI, Defender.audienceFace(true, start + 40.0));
        return a;
    }

    /** The {@code Scenarios.teleopAutoScoreSolo} baseline (the sim driver's collectThenScore and the 0:20 park). */
    public static Run baseline(long seed, Arena arena, KineticPort kinetic) {
        matchShovelPlant();
        matchWallSensorPlant();
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(seed, kinetic);
        if (arena == Arena.PARTNER_AND_DEFENDER) {
            StaticBoxes boxes = new StaticBoxes();
            boxes.add(true, true, 1.10, 0.25, 0.0, null);
            boxes.add(false, false, 1.25, 0.75, 0.0, StaticBoxes.patrol(1.25, 0.75, 2.40, 0.75, 0.6, 3.0));
            run.world.arena = boxes;
        }
        return new Run(run, null);
    }

    /**
     * The shovel's servo map set to the sim plant's own ({@code ShovelPlant.unitsFor}: 0 at STOW, +1, 180 deg per
     * unit). The tuning defaults (0.95, -1, 355, [MEASURE]) do not match the plant, so in every match sim a GATE then
     * STOW drives the bail onto its INSERT shoes and no ball is captured after it (reported to the integrator). Both
     * the autonomous run and the baseline get the same map, so the comparison stays fair.
     */
    static void matchShovelPlant() {
        QbTuning.Shovel.STOW_SERVO_POS = 0.0;
        QbTuning.Shovel.SERVO_SIGN = 1;
        QbTuning.Shovel.SERVO_DEG_PER_UNIT = org.firstinspires.ftc.teamcode.sim.ShovelPlant.SERVO_DEG_PER_UNIT;
    }

    /**
     * The analog wall lasers' gain set to the sim plant's own ({@code SimBus.WallVolts}: 1 V per m, 0 to 3.3 m). The
     * tuning default (1000 / 3.3 mm per V: 0 to 1 m, [MEASURE] FL-LOC-6) does not match the plant, so in every match sim
     * the three lasers read 0.3 of the true range: localization refuses them and the wall-beam robot evidence would see
     * a robot in every beam (reported to the integrator). Both the autonomous run and the baseline get the same gain.
     */
    static void matchWallSensorPlant() {
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = SIM_LASER_MM_PER_V;
        }
    }

    /** The sim plant's analog laser scale (mm per V): {@code SimBus.WallVolts.V_PER_M} = 1 V per m. */
    static final double SIM_LASER_MM_PER_V = 1000.0;
    /** The tuning default of the analog lasers' gain (mm per V). */
    static final double DEFAULT_LASER_MM_PER_V = 303.0303;

    /** {@code Autonomy.ENABLED}, the shovel map, and the laser gain back to their defaults. */
    public static void restore() {
        QbTuning.Shovel.STOW_SERVO_POS = 0.95;
        QbTuning.Shovel.SERVO_SIGN = -1;
        QbTuning.Shovel.SERVO_DEG_PER_UNIT = 355.0;
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = DEFAULT_LASER_MM_PER_V;
        }
        QbTuning.Autonomy.ENABLED = false;
    }

    private static TeleOpRun build(String name, long seed, SimWorld.Options o, RobotHooks hooks, DriverPolicy policy,
                                   int preload, KineticPort kinetic) {
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.kind(MatchInputs.Kind.TELEOP);
        r.phase(MatchInputs.Phase.INIT);
        r.robot.localization().hives().assume(TagMap.HIVE_RED, o.redHiveAudUp);
        r.robot.localization().hives().assume(TagMap.HIVE_BLUE, o.blueHiveAudUp);
        r.world.placeTurretAtZeroStop();
        BallWorld w = r.world.balls();
        for (int i = 0; i < preload; i++) {
            w.preload(Ball.POLLEN, Alliance.RED);
        }
        SimDriver d = new SimDriver(r.parts.gamepads, new SimBindings(false), seed ^ DRIVER_SALT);
        TeleOpRun run = new TeleOpRun(name, seed, r, d, policy);
        FieldBalls.garden(run.balls, Alliance.RED);
        FieldBalls.garden(run.balls, Alliance.BLUE);
        FieldBalls.looseAfterAuto(run.balls, run.seed, Scenarios.TELEOP_LOOSE_POLLEN);
        return run;
    }

    /**
     * The drive team of an AUTONOMOUS run: the INIT routine (alliance RED, the AUTONOMOUS hold, the count of 2, the
     * hands-off confirm), then hands off for the whole match.
     */
    public static final class Autonomous implements DriverPolicy {
        private int step;

        @Override
        public String name() {
            return "autonomous";
        }

        @Override
        public void init(TeleOpRun run) {
            SimDriver d = run.driver;
            double t = run.sinceInitS();
            d.mode("AUTONOMOUS");
            d.sticks(0.0, 0.0, 0.0);
            if (step == 0 && t >= 0.2) {
                d.press("ALLIANCE_RED");
                step = 1;
            }
            if (step == 1 && t >= 0.6) {
                d.holdTimed("MODE_AUTONOMOUS");
                step = 2;
            }
            if (step >= 2 && step < 4 && t >= 2.0 + 0.3 * (step - 2)) {
                d.press("COUNT_UP");
                step++;
            }
            if (step == 4 && t >= 4.0) {
                d.holdTimed("INIT_CONFIRM");
                step++;
            }
        }

        private double pushFwd;

        /** From the next loop on, gamepad 1's forward stick at {@code forward} (0: idle again). */
        public void push(double forward) {
            pushFwd = forward;
        }

        @Override
        public void decide(TeleOpRun run) {
            run.driver.mode("AUTONOMOUS");
            run.driver.sticks(pushFwd, 0.0, 0.0);
        }
    }
}
