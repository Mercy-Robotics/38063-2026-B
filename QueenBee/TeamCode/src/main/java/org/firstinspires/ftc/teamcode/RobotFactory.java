package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.autonomy.AutonomyWiring;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldWiring;

/**
 * The production wiring ({@code Robot.create}, M5-PLAN.md 7 step 1): one {@link TuningShadow} shared by {@code Robot}
 * (step 3 diffs it), the {@link TeleOpProgram} (step 7 {@code DriverIntent} with {@code ForcedPark}, step 10
 * {@code TeleOpDrive}, the rumble and LED after step 9), and the {@link Superstructure} (steps 9 and 11, its mechanism
 * controllers made through {@link KineticPort#mechanismControl}). The INIT health lines of ARCHITECTURE.md 7.1 and G31
 * (the pit switches, the shovel v2 placeholder, the pull bench warning) go into {@link Parts#health()}, and a FATAL
 * finding puts the superstructure in its drive-only safe mode. The OpMode shells, the sim, and the tests use the same
 * wiring. Setup only (allocates).
 * <p>
 * AUTONOMY.md 3 and 17: the world model ({@link WorldWiring}, lane B) goes into every match robot; the element-aware
 * AUTO ({@link AutoWiring}, lane A) and the autonomous TeleOp ({@link AutonomyWiring}, lane C) attach through their own
 * wiring classes, so the lanes never edit this file.
 */
public final class RobotFactory {
    private RobotFactory() {
    }

    /**
     * The robot's base hooks (M5 review M1): the match log ({@code recorder}, the shell's {@code InputLog}; null: none),
     * the committed shot surfaces read through {@code assets} ({@code assets/queenbee/} in the app; null: none, so
     * AUTO_SCORE and AIM_ASSIST refuse every shot), the threaded practice-rebuild {@code worker} (null: none), and the
     * process-wide rebuild {@code carry} (null: a fresh one). Pure; {@code RobotBaseTest} checks it.
     */
    public static RobotHooks robotBase(InputRecorder recorder, ShotSurfaceSource.Opener assets, ComputeWorker worker,
                                       ShotSurfaceRebuild.Carry carry) {
        return new RobotHooks(null, null, recorder, assets != null ? ShotSurfaceSource.fromStreams(assets) : null,
                worker, carry);
    }

    /** A TeleOp robot ({@code QbTeleOp} or {@code QbManualTeleOp}) on {@code parts}. */
    public static Robot teleop(Parts parts, Clock clock, KineticPort kinetic, Bindings.OpMode opMode, RobotHooks base) {
        return new Robot(parts, clock, kinetic, teleopHooks(parts, kinetic, opMode, base));
    }

    /**
     * The TeleOp hooks over {@code base} (its recorder, shot surfaces, worker, and carry are kept; its request source,
     * drive step, superstructure, and tuning view are replaced). {@code parts} may be null (no health lines).
     */
    public static RobotHooks teleopHooks(Parts parts, KineticPort kinetic, Bindings.OpMode opMode, RobotHooks base) {
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(opMode, view);
        Superstructure sup = new Superstructure(kinetic != null ? kinetic : KineticPort.NONE);
        if (parts != null) {
            HealthReport h = parts.health();
            h.addPitSwitches(view);
            h.addShovelV2Placeholder();
            h.addBenchCalibrationPlaceholders(view);
            int bench = view.slotOf("Shovel.PULL_BENCH_PASSED", 0);
            h.addPullBenchWarning(bench >= 0 && view.getBoolean(bench));
            sup.degraded.setFatal(h.hasFatal());
        }
        RobotHooks b = withSharedInlineWorker(base != null ? base : new RobotHooks());
        WorldStep world = WorldWiring.create(view);
        return AutonomyWiring.attach(b.withTeleOp(program, view).withSuperstructure(sup), view, world);
    }

    /**
     * The sim's inline worker made here instead of inside {@code Robot} (lane C open item 1), so the planner and the path
     * service post to the same worker {@code Robot} steps at step 12. Unchanged when {@code b} has a worker or does not
     * ask for an inline one.
     */
    private static RobotHooks withSharedInlineWorker(RobotHooks b) {
        return b.worker == null && b.inlineRebuild ? b.withWorker(ComputeWorker.inline(MonotonicClock.INSTANCE)) : b;
    }

    /** An AUTO robot ({@code QbAuto}) on {@code parts} (AUTONOMY.md 3; lane A wires the shell to it). */
    public static Robot auto(Parts parts, Clock clock, KineticPort kinetic, RobotHooks base) {
        return new Robot(parts, clock, kinetic, autoHooks(parts, kinetic, base));
    }

    /**
     * The AUTO hooks over {@code base} (its recorder, shot surfaces, worker, and carry are kept): a fresh tuning view,
     * the world model, and lane A's request source, drive step, and superstructure. {@code parts} may be null.
     */
    public static RobotHooks autoHooks(Parts parts, KineticPort kinetic, RobotHooks base) {
        TuningShadow view = new TuningShadow();
        RobotHooks b = withSharedInlineWorker(base != null ? base : new RobotHooks()).withTuning(view);
        return AutoWiring.hooks(parts, kinetic != null ? kinetic : KineticPort.NONE, b, WorldWiring.create(view));
    }
}
