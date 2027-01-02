package org.firstinspires.ftc.teamcode.sim.autonomy;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.RobotHooks;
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
 * The autonomy sim runs: the TeleOp field of {@code Scenarios.teleopAutoScoreSolo}, the production TeleOp program with
 * {@link AutonomyWiring}, an inline compute worker, and optional other robots. The AUTONOMOUS mode is picked in INIT
 * with {@code Autonomy.ENABLED} on for the run: call {@link #restore} after each run.
 */
public final class AutonomySim {
    static final long DRIVER_SALT = 0x5D1F7E0BL;

    private AutonomySim() {
    }

    /** No robots; a parked partner and a patrolling defender on our half; or driving agents with contact physics. */
    public enum Arena { NONE, PARTNER_AND_DEFENDER, AGENTS }

    /**
     * Who decides (the rule planner or the search planner) and what it sees (the sim's truth, or the world model on the
     * sim webcam). RULES_WEBCAM is what {@code RobotFactory.teleopHooks} ships.
     */
    public enum Stack { RULES_TRUTH, PLANNER_TRUTH, PLANNER_WEBCAM, RULES_WEBCAM }

    /** The webcam mount pitch (deg down). */
    public static final double WEBCAM_PITCH_DEG = 25.0;

    public static final class Run {
        public final TeleOpRun run;
        /** Null for the baseline. */
        public final AutonomousTeleOp autonomy;
        public final ContactJudge judge = new ContactJudge();
        /** Null for the baseline. */
        public Autonomous policy;

        Run(TeleOpRun run, AutonomousTeleOp autonomy) {
            this.run = run;
            this.autonomy = autonomy;
            run.perLoop(() -> judge.step(run.x(), run.y(), run.heading(), run.world.arena, run.sinceInitS(),
                    machine()));
        }

        /** An assist, the forced park, or the autonomy is driving. */
        public boolean machine() {
            TeleOpProgram p = run.runner.robot.teleop();
            if (p.intent().assists().kind() != Assists.Kind.NONE || p.intent().forcedPark().active()) {
                return true;
            }
            return autonomy != null && (autonomy.state() == AutonomousTeleOp.State.RUNNING
                    || autonomy.state() == AutonomousTeleOp.State.PLANNING);
        }

        /** INIT, START, and play to the end. */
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

    /** The rule planner on the sim's truth. */
    public static Run autonomous(long seed, Arena arena, KineticPort kinetic) {
        return autonomous(seed, arena, kinetic, null, true);
    }

    public static Run autonomous(long seed, Arena arena, KineticPort kinetic, StepMeter meter, boolean enabled) {
        return autonomous(seed, arena, kinetic, meter, enabled, Stack.RULES_TRUTH);
    }

    /**
     * {@code meter} (or null) wraps steps 7 and 10; {@code enabled} off gives the plain TeleOp program with the same
     * wiring and the sticks idle.
     */
    public static Run autonomous(long seed, Arena arena, KineticPort kinetic, StepMeter meter, boolean enabled,
                                 Stack stack) {
        matchWallSensorPlant();
        QbTuning.Autonomy.ENABLED = enabled;
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(Bindings.OpMode.QB_TELEOP, view);
        Superstructure sup = new Superstructure(kinetic);
        TruthWorld truth = new TruthWorld();
        CameraModel camera = null;
        WorldStep world = truth;
        if (stack == Stack.PLANNER_WEBCAM || stack == Stack.RULES_WEBCAM) {
            camera = CameraModel.fromConfigAtPitch(Math.toRadians(WEBCAM_PITCH_DEG));
            world = new WorldModel(view, camera, PartnerPreset.P1_LEAVE_PARK);
        }
        // On the sim's loop clock, never the host's: the job time limits, and so the run, repeat for a seed.
        ComputeWorker worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
        TaskPlanner primary = stack == Stack.PLANNER_TRUTH || stack == Stack.PLANNER_WEBCAM
                ? new PlannerService(worker, () -> 0L, PlannerConfig.from(view),
                        new DetourLegTimes(LegTimes.STRAIGHT))
                : null;
        RobotHooks hooks = AutonomyWiring.attach(new RobotHooks().withWorker(worker).withTeleOp(program, view)
                .withSuperstructure(sup), view, world, primary, null);
        AutonomousTeleOp autonomy = (AutonomousTeleOp) hooks.requests;
        if (meter != null) {
            hooks = hooks.withRequests(meter.requests(hooks.requests)).withDrive(meter.drive(hooks.drive));
        }
        SimWorld.Options o = Scenarios.teleopOptions(seed);
        Autonomous policy = new Autonomous();
        TeleOpRun run = build("teleop-autonomous-" + arena.name().toLowerCase(Locale.ROOT) + "-" + seed,
                seed, o, hooks, policy, 2, kinetic);
        truth.bind(run.world, Alliance.RED, o.redHiveAudUp);
        if (camera != null) {
            GeometricWebcam.on(run.world, camera, new GeometricWebcam.Options());
        }
        if (arena == Arena.AGENTS) {
            agents(run.world);
        }
        if (arena == Arena.PARTNER_AND_DEFENDER) {
            run.world.arena = partnerAndDefender();
        }
        Run out = new Run(run, autonomy);
        out.policy = policy;
        return out;
    }

    /**
     * Driving agents for a TELEOP-only run: a partner that parks partly in our LOADING ZONE, an opponent cycler, and an
     * opponent defender at our audience face from 40 s in.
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

    /** The {@code Scenarios.teleopAutoScoreSolo} drive team. */
    public static Run baseline(long seed, Arena arena, KineticPort kinetic) {
        matchWallSensorPlant();
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(seed, kinetic);
        if (arena == Arena.PARTNER_AND_DEFENDER) {
            run.world.arena = partnerAndDefender();
        }
        return new Run(run, null);
    }

    /** The partner parks by our GARDEN; the defender patrols across our audience score spots. */
    private static StaticBoxes partnerAndDefender() {
        StaticBoxes boxes = new StaticBoxes();
        boxes.add(true, true, 1.10, 0.25, 0.0, null);
        boxes.add(false, false, 1.25, 0.75, 0.0, StaticBoxes.patrol(1.25, 0.75, 2.40, 0.75, 0.6, 3.0));
        return boxes;
    }

    /**
     * Matches the wall lasers' gain to the sim plant (the robot default is still to MEASURE), and turns on the wall-
     * beam robot evidence that needs it.
     */
    static void matchWallSensorPlant() {
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = SIM_LASER_MM_PER_V;
        }
        QbTuning.World.WALL_ROBOT_RANGE_M = SIM_WALL_ROBOT_RANGE_M;
    }

    static final double SIM_WALL_ROBOT_RANGE_M = 0.6;
    /** The sim plant's laser scale: 1 V per m. */
    static final double SIM_LASER_MM_PER_V = 1000.0;
    /** The tuning default. */
    static final double DEFAULT_LASER_MM_PER_V = 303.0303;

    public static void restore() {
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = DEFAULT_LASER_MM_PER_V;
        }
        QbTuning.World.WALL_ROBOT_RANGE_M = 0.0;
        QbTuning.Autonomy.ENABLED = false;
    }

    private static TeleOpRun build(String name, long seed, SimWorld.Options o, RobotHooks hooks, DriverPolicy policy,
                                   int preload, KineticPort kinetic) {
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.kind(MatchInputs.Kind.TELEOP);
        r.phase(MatchInputs.Phase.INIT);
        r.robot.localization().hives().assume(TagMap.HIVE_RED, o.redHiveAudUp);
        r.robot.localization().hives().assume(TagMap.HIVE_BLUE, o.blueHiveAudUp);
        r.world.placeTurretAtStartStop(); // the drive team confirms it there in INIT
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

    /** Hands off for the whole match after the INIT routine. */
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

        /** From the next loop on, gamepad 1's forward stick (0: idle again). */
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
