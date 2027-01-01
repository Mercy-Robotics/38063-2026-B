package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.autonomy.AutonomyWiring;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.sim.teleop.SimDriver;
import org.firstinspires.ftc.teamcode.sim.teleop.SimBindings;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/** Scratch: the self-driving TELEOP on the field and robot an AUTO run left behind. */
public final class FullTeleop {
    public static AutonomySim.Run after(MatchRunner auto, long seed) {
        AutonomySim.matchWallSensorPlant();
        QbTuning.Autonomy.ENABLED = true;
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(Bindings.OpMode.QB_TELEOP, view);
        Superstructure sup = new Superstructure(KineticPort.NONE);
        TruthWorld truth = new TruthWorld();
        ComputeWorker worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
        boolean useTruth = org.firstinspires.ftc.teamcode.sim.auto.FullMatch.TRUTH;
        org.firstinspires.ftc.teamcode.perception.CameraModel camera = org.firstinspires.ftc.teamcode.perception.CameraModel.fromConfig();
        org.firstinspires.ftc.teamcode.world.WorldStep world = useTruth ? truth
                : new org.firstinspires.ftc.teamcode.world.WorldModel(view, camera, org.firstinspires.ftc.teamcode.world.PartnerPreset.P1_LEAVE_PARK);
        RobotHooks hooks = AutonomyWiring.attach(new RobotHooks().withWorker(worker).withTeleOp(program, view)
                .withSuperstructure(sup), view, world, null, null);
        MatchRunner r = new MatchRunner(auto, hooks);
        r.kind(MatchInputs.Kind.TELEOP);
        if (useTruth) {
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_RED, r.world.hives().audUpAt(0, r.world.nowNs()));
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_BLUE, r.world.hives().audUpAt(1, r.world.nowNs()));
        } else {
            org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam.on(r.world, camera, null);
        }
        AutonomySim.Autonomous policy = new AutonomySim.Autonomous();
        SimDriver d = new SimDriver(r.parts.gamepads, new SimBindings(false), seed);
        TeleOpRun run = new TeleOpRun("full-match-" + seed, seed, r, d, policy);
        Alliance al = org.firstinspires.ftc.teamcode.sim.auto.FullMatch.AL;
        int hive = al == Alliance.RED ? 0 : 1;
        truth.bind(r.world, al, r.world.hives().audUpAt(hive, r.world.nowNs()));
        AutonomySim.Run out = new AutonomySim.Run(run, (AutonomousTeleOp) hooks.requests);
        out.policy = policy;
        out.seen = world.view();
        run.perLoop(() -> truth.bind(r.world, al, r.world.hives().audUpAt(hive, r.world.nowNs())));
        policy.preload = r.world.balls().controlled();
        return out;
    }
}
