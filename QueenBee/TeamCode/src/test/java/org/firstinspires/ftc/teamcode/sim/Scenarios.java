package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * Sim scenarios on the real {@code Robot}: idle and driving runs, localization routes, fusion disturbances,
 * auto-spin races, and TeleOp matches. Every number here is a scenario setting [est], not a robot value.
 */
public final class Scenarios {
    /** The square's corner (F, m) and side. */
    public static final double SQUARE_X0 = 0.9;
    public static final double SQUARE_Y0 = 0.9;
    public static final double SQUARE_SIDE_M = 1.2;
    /** Each leg's time budget on the loop clock (s). */
    public static final double LEG_BUDGET_S = 6.0;

    private Scenarios() {
    }

    /** A runner with sticks drive (zero sticks), ready in INIT. */
    public static MatchRunner sticks(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        return new MatchRunner(o, mode, kinetic, new RobotHooks());
    }

    /** {@code init-still}: INIT, robot still, nothing moves. */
    public static MatchRunner initStill(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.phase(MatchInputs.Phase.INIT);
        return r;
    }

    /** {@code idle}: TeleOp RUNNING, still, sticks at zero, far from walls. */
    public static MatchRunner idle(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.loops(20);                                          // INIT until the Pinpoint is READY
        r.phase(MatchInputs.Phase.RUNNING);
        return r;
    }

    /** A runner whose drive step is a {@link PedroBridge}; returned with its bridge. */
    public static final class PedroRun {
        public final MatchRunner runner;
        public final PedroBridge bridge;

        PedroRun(MatchRunner runner, PedroBridge bridge) {
            this.runner = runner;
            this.bridge = bridge;
        }

        /**
         * Requests a straight leg to (x, y, heading) and runs loops until {@link LegEnd} ends it (ARRIVED or TIMED_OUT);
         * returns the final leg state.
         */
        public LegEnd.State leg(double x0, double y0, double h0, double x1, double y1, double h1) {
            Path p = PedroRig.line(x0, y0, h0, x1, y1, h1);
            bridge.follow(p, x1, y1, h1, LEG_BUDGET_S);
            int guard = (int) ((LEG_BUDGET_S + 2.0) / 0.01);
            for (int i = 0; i < guard; i++) {
                runner.loop();
                if (!bridge.pending()) {
                    LegEnd.State s = bridge.legState();
                    if (s == LegEnd.State.ARRIVED || s == LegEnd.State.TIMED_OUT) {
                        return s;
                    }
                }
            }
            return bridge.legState();
        }
    }

    /** A Pedro-driven runner in INIT (the caller starts it). */
    public static PedroRun pedro(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        PedroBridge bridge = new PedroBridge(kinetic);
        MatchRunner r = new MatchRunner(o, mode, kinetic, new RobotHooks().withDrive(bridge));
        return new PedroRun(r, bridge);
    }

    /**
     * RUNNING, four 2.4 m rows 0.6 m apart, about 11 m of driving; rows never cross, so Pedro's closest-point
     * search cannot jump ahead.
     */
    public static PedroRun driveQuiet(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        o.start(0.6, 0.6, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);                                  // staggered enables
        double lo = 0.6;
        double hi = 3.0;
        Path rows = Paths.through(PedroRig.pose(lo, 0.6, 0.0), PedroRig.pose(hi, 0.6, 0.0),
                PedroRig.pose(hi, 1.2, 0.0), PedroRig.pose(lo, 1.2, 0.0), PedroRig.pose(lo, 1.8, 0.0),
                PedroRig.pose(hi, 1.8, 0.0), PedroRig.pose(hi, 2.4, 0.0), PedroRig.pose(lo, 2.4, 0.0)).tangent();
        run.bridge.follow(rows, lo, 2.4, StrictMath.PI, 30.0);
        return run;
    }

    /** A 1.2 m square from (0.9, 0.9), four legs ended by {@link LegEnd}. */
    public static PedroRun driveSquare(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic,
                                       LegEnd.State[] legStates) {
        o.start(SQUARE_X0, SQUARE_Y0, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);
        double s = SQUARE_SIDE_M;
        double[][] c = {{SQUARE_X0, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0 + s},
                {SQUARE_X0, SQUARE_Y0 + s}, {SQUARE_X0, SQUARE_Y0}};
        for (int i = 0; i < 4; i++) {
            legStates[i] = run.leg(c[i][0], c[i][1], 0.0, c[i + 1][0], c[i + 1][1], 0.0);
        }
        return run;
    }

    // ---- TeleOp match scenarios (sim/teleop)

    /** The TeleOp scenario names. */
    public static final String TELEOP_AUTOSCORE_SOLO = "teleop-autoscore-solo";
    public static final String TELEOP_MANUAL = "teleop-manual";
    public static final String TELEOP_ENDGAME_PARK = "teleop-endgame-park-";
    public static final String TELEOP_EH_LOSS = "teleop-eh-loss";
    public static final String TELEOP_GATE_STUCK = "teleop-gate-stuck";
    public static final String TELEOP_JAM = "teleop-jam";
    public static final String TELEOP_FLOWER_PULL = "teleop-flower-pull";
    /** INIT before START in every TeleOp scenario (s): room for the INIT routine and its 1 s confirm. */
    public static final double TELEOP_INIT_S = 6.0;
    /** Loose POLLEN that AUTO left on our half in the TeleOp layouts [est]. */
    public static final int TELEOP_LOOSE_POLLEN = 10;
    /** The driver's seed is the run's seed with this salt (its own stream). */
    static final long DRIVER_SALT = 0x5D1F7E0BL;

    /** The production TeleOp hooks on one inline worker shared by the path service and the practice rebuild. */
    public static RobotHooks teleopHooks(KineticPort kinetic, boolean manualOpMode) {
        return org.firstinspires.ftc.teamcode.RobotFactory.teleopHooks(null, kinetic,
                manualOpMode ? org.firstinspires.ftc.teamcode.config.Bindings.OpMode.QB_MANUAL_TELEOP
                        : org.firstinspires.ftc.teamcode.config.Bindings.OpMode.QB_TELEOP,
                new RobotHooks().withInlineRebuild(true));
    }

    /** The TeleOp options: the ball world on (RED), tags, field blockers, per-seed spreads, the drawn shot truth. */
    public static SimWorld.Options teleopOptions(long seed) {
        SimWorld.Options o = new SimWorld.Options().seed(seed).spread(true).balls(true)
                .alliance(org.firstinspires.ftc.teamcode.game.Alliance.RED)
                .ballTruth(org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld.Kind.DRAWN)
                .tags(true).fieldBlockers(true);
        o.start(0.6, 1.2, 0.0);
        return o;
    }

    /** A TeleOp run in INIT (CHARGED timing), the robot preloaded with {@code preload} POLLEN; no field layout yet. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleop(String name, long seed, SimWorld.Options o,
            org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy policy, boolean manualOpMode, int preload,
            KineticPort kinetic) {
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, teleopHooks(kinetic, manualOpMode));
        r.kind(MatchInputs.Kind.TELEOP);
        r.phase(MatchInputs.Phase.INIT);
        // HIVE states are ASSUMED from AUTO so the turret has a shot target; the first fitting frames confirm them.
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_RED, o.redHiveAudUp);
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_BLUE, o.blueHiveAudUp);
        // the team sets the turret on its ZERO stop before the INIT confirm (the policy's Init holds the confirm)
        r.world.placeTurretAtZeroStop();
        org.firstinspires.ftc.teamcode.sim.ball.BallWorld w = r.world.balls();
        for (int i = 0; i < preload; i++) {
            w.preload(org.firstinspires.ftc.teamcode.sim.ball.Ball.POLLEN,
                    org.firstinspires.ftc.teamcode.game.Alliance.RED);
        }
        org.firstinspires.ftc.teamcode.sim.teleop.SimDriver d = new org.firstinspires.ftc.teamcode.sim.teleop.SimDriver(
                r.parts.gamepads, new org.firstinspires.ftc.teamcode.sim.teleop.SimBindings(manualOpMode),
                seed ^ DRIVER_SALT);
        return new org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun(name, seed, r, d, policy);
    }

    /** Both GARDENs and the loose POLLEN AUTO left on our half [est]. */
    static void teleopLayout(org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run) {
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.garden(run.balls,
                org.firstinspires.ftc.teamcode.game.Alliance.RED);
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.garden(run.balls,
                org.firstinspires.ftc.teamcode.game.Alliance.BLUE);
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.looseAfterAuto(run.balls, run.seed, TELEOP_LOOSE_POLLEN);
    }

    /** {@code teleop-autoscore-solo}: AUTO_SCORE, {@code collectThenScore}, 2 preloaded, the TeleOp field. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopAutoScoreSolo(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_AUTOSCORE_SOLO + "-" + seed, seed,
                teleopOptions(seed), org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.parkAt(
                        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 2), 20.0),
                false, 2, k);
        teleopLayout(run);
        return run;
    }

    /** {@code teleop-manual}: MANUAL picked in INIT, {@code manualPresets}, 2 preloaded, the TeleOp field. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopManual(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_MANUAL + "-" + seed, seed,
                teleopOptions(seed), org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.manualPresets(2), false, 2,
                k);
        teleopLayout(run);
        return run;
    }

    /** Where the forced park starts from ({@code teleop-endgame-park-<from>}). */
    public enum ParkFrom {
        /** The far corner of the field from our LOADING ZONE. */
        FAR_SPOT,
        /** MANUAL with the lift held up from 0:30 to the takeover. */
        LIFT_UP,
        /** A partner robot standing on the nearest park spot (our LOADING ZONE's middle). */
        PARTNER_ON_SPOT,
        /** A FLOWER pull still draining at the takeover. */
        PULL_MID_DRAIN,
        /** As PARTNER_ON_SPOT with an opponent there that drives back to its spot. */
        OPPONENT_ON_SPOT;

        public String scenario() {
            return TELEOP_ENDGAME_PARK + name().toLowerCase(java.util.Locale.ROOT).replace('_', '-');
        }
    }

    /** Friction of a parked mecanum robot pushed sideways, brakes on (g) [est]. */
    public static final double PARKED_BRAKE_G = 0.2;

    /** The partner's spot for {@link ParkFrom#PARTNER_ON_SPOT}: in our LOADING ZONE, against the wall (F, m, rad). */
    public static double[] partnerSpot() {
        double half = 0.5 * 18.0 * 0.0254;
        return new double[]{FieldConfig.ZONE_LOADING_RED_X_MIN_M + half,
                0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M), 0.0};
    }

    /** The driver never parks and keeps pushing the sticks from 0:15; the forced park must ignore it. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopEndgamePark(ParkFrom from, long seed,
                                                                                       KineticPort k) {
        return teleopEndgamePark(from, seed, 0, k);
    }

    /** With {@code preload} POLLEN aboard at the start (FAR_SPOT and LIFT_UP: the driver scores and collects). */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopEndgamePark(ParkFrom from, long seed,
                                                                                       int preload, KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy p;
        switch (from) {
            case FAR_SPOT:
                o.start(FieldConfig.FIELD_SIZE_M - 0.5, 0.5, StrictMath.PI);
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.keepPushing(
                        preload > 0 ? org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", preload)
                                : org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.idle("AUTO_SCORE", 0), 15.0);
                break;
            case LIFT_UP:
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.liftUpThenPush(
                        preload > 0 ? org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.manualPresets(preload)
                                : org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.idle("MANUAL", 0), 30.0, 15.0);
                break;
            case PARTNER_ON_SPOT:
            case OPPONENT_ON_SPOT:
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.lateParkThenPush(4.5);
                break;
            default:
                o.start(FieldConfig.FIELD_SIZE_M - 0.6, 1.2, StrictMath.PI);
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.latePull(18.0);
                break;
        }
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(from.scenario() + "-" + seed, seed, o, p,
                false, preload, k);
        teleopLayout(run);
        // walls, HIVE legs, and a solid partner: the pushing driver stays on the field
        org.firstinspires.ftc.teamcode.sim.world.Arena arena =
                org.firstinspires.ftc.teamcode.sim.world.Arena.attach(run.world);
        org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam.on(run.world,
                org.firstinspires.ftc.teamcode.perception.CameraModel.fromConfig(), null);
        if (from == ParkFrom.PARTNER_ON_SPOT || from == ParkFrom.OPPONENT_ON_SPOT) {
            double[] s = partnerSpot();
            if (from == ParkFrom.PARTNER_ON_SPOT) {
                arena.add(true, true, s[0], s[1], s[2],
                        org.firstinspires.ftc.teamcode.sim.world.AgentPolicy.STATIONARY).brakeG = PARKED_BRAKE_G;
            } else {
                arena.add(false, false, s[0], s[1], s[2], org.firstinspires.ftc.teamcode.sim.world.Scripted.of(
                        new double[][] {{0.0, s[0], s[1], s[2]}}));
            }
        }
        return run;
    }

    /** AUTO_SCORE with 4 preloaded; the EH cable is pulled mid-volley for {@code downS} seconds. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopEhLoss(long seed, double downS,
                                                                                 KineticPort k) {
        final org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_EH_LOSS + "-" + seed, seed,
                teleopOptions(seed),
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 4), false, 4, k);
        teleopLayout(run);
        final long[] pulledNs = {Long.MIN_VALUE};
        run.perLoop(() -> {
            if (pulledNs[0] == Long.MIN_VALUE && run.balls.launcher().launches >= 1) {
                pulledNs[0] = run.nowNs();
                run.world.ehPulled();
            } else if (pulledNs[0] != Long.MIN_VALUE && !run.world.ehFresh()
                    && run.nowNs() - pulledNs[0] >= (long) (downS * 1e9)) {
                run.world.ehRestored();
            }
        });
        return run;
    }

    /** {@code teleop-gate-stuck}: AUTO_SCORE with 4 preloaded and the gate crank stuck from the start. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopGateStuck(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_GATE_STUCK + "-" + seed, seed,
                teleopOptions(seed),
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 4), false, 4, k);
        run.balls.gate().stuck = true;
        return run;
    }

    /** One POLLEN ahead of the mouth and a wedge that frees after {@code freesAfter} reverse bursts (0: never). */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopJam(long seed, int freesAfter,
                                                                              KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_JAM + "-" + seed, seed, o,
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.idle("AUTO_SCORE", 0), false, 0, k);
        // at the roller once it turns (the shovel's move at START would knock it away): the robot never drives to it
        double ahead = org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture.touchX(
                FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0);
        boolean[] in = {false};
        run.perLoop(() -> {
            if (!in[0] && run.balls.robot().intakeSurfaceMps()
                    > 2.0 * org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture.MIN_ROLLER_MPS) {
                in[0] = true;
                run.balls.spawn(org.firstinspires.ftc.teamcode.sim.ball.Ball.POLLEN,
                        org.firstinspires.ftc.teamcode.game.Alliance.RED, o.startXM + ahead, o.startYM);
            }
        });
        run.balls.path().wedged = true;
        run.balls.path().wedgeFreesAfter = freesAfter;
        return run;
    }

    /** {@code flowerFirst} by the red-wall FLOWER; the pull is refused with balls aboard or an unentered count. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopFlowerPull(long seed, int preload,
                                                                                      boolean countEntered,
                                                                                      KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        o.start(0.9, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, StrictMath.PI);
        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy p = countEntered
                ? org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.flowerFirst(preload)
                : org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.flowerFirstNoCount(preload);
        return teleop(TELEOP_FLOWER_PULL + "-" + seed, seed, o, p, false, preload, k);
    }
}
