package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.autonomy.AutonomyWiring;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy;
import org.firstinspires.ftc.teamcode.sim.teleop.SimBindings;
import org.firstinspires.ftc.teamcode.sim.teleop.SimDriver;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;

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

    /** Where the arena robots stand: none, or a parked partner plus a patrolling defender on our half. */
    public enum Arena { NONE, PARTNER_AND_DEFENDER }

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
        matchShovelPlant();
        QbTuning.Autonomy.ENABLED = enabled;
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(Bindings.OpMode.QB_TELEOP, view);
        Superstructure sup = new Superstructure(kinetic);
        TruthWorld truth = new TruthWorld();
        ComputeWorker worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
        RobotHooks hooks = AutonomyWiring.attach(new RobotHooks().withWorker(worker).withTeleOp(program, view)
                .withSuperstructure(sup), view, truth);
        AutonomousTeleOp autonomy = (AutonomousTeleOp) hooks.requests;
        if (meter != null) {
            hooks = hooks.withRequests(meter.requests(hooks.requests)).withDrive(meter.drive(hooks.drive));
        }
        SimWorld.Options o = Scenarios.teleopOptions(seed);
        Autonomous policy = new Autonomous();
        TeleOpRun run = build("teleop-autonomous-" + arena.name().toLowerCase(java.util.Locale.ROOT) + "-" + seed,
                seed, o, hooks, policy, 2, kinetic);
        truth.bind(run.world, Alliance.RED, o.redHiveAudUp);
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

    /** The {@code Scenarios.teleopAutoScoreSolo} baseline (the sim driver's collectThenScore and the 0:20 park). */
    public static Run baseline(long seed, Arena arena, KineticPort kinetic) {
        matchShovelPlant();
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

    /** {@code Autonomy.ENABLED} and the shovel map back to their defaults. */
    public static void restore() {
        QbTuning.Shovel.STOW_SERVO_POS = 0.95;
        QbTuning.Shovel.SERVO_SIGN = -1;
        QbTuning.Shovel.SERVO_DEG_PER_UNIT = 355.0;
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
