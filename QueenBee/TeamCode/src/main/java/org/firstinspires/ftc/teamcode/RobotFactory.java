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

/** The production wiring shared by the OpModes, the sim, and the tests. Setup only (allocates). */
public final class RobotFactory {
    private RobotFactory() {
    }

    /**
     * Hooks with the match log, the shot surfaces read through {@code assets} (null: none, so AUTO_SCORE and AIM_ASSIST
     * refuse every shot), the threaded practice-rebuild worker, and its carry. Every argument may be null.
     */
    public static RobotHooks robotBase(InputRecorder recorder, ShotSurfaceSource.Opener assets,
            ComputeWorker worker, ShotSurfaceRebuild.Carry carry) {
        return new RobotHooks(null, null, recorder)
                .withShotSurfaces(assets != null ? ShotSurfaceSource.fromStreams(assets) : null)
                .withWorker(worker)
                .withShotCarry(carry);
    }

    public static Robot teleop(Parts parts, Clock clock, KineticPort kinetic, Bindings.OpMode opMode, RobotHooks base) {
        return new Robot(parts, clock, kinetic, teleopHooks(parts, kinetic, opMode, base));
    }

    /**
     * The TeleOp hooks over {@code base}, keeping its recorder, shot surfaces, worker, and carry. {@code parts} may be
     * null (no health lines).
     */
    public static RobotHooks teleopHooks(Parts parts, KineticPort kinetic, Bindings.OpMode opMode, RobotHooks base) {
        TuningShadow view = new TuningShadow();
        TeleOpProgram program = new TeleOpProgram(opMode, view);
        Superstructure sup = new Superstructure(kinetic != null ? kinetic : KineticPort.NONE);
        if (parts != null) {
            HealthReport h = parts.health();
            h.addConfigLines(view);
            sup.degraded.setFatal(h.hasFatal());
        }
        RobotHooks b = withSharedInlineWorker(base != null ? base : new RobotHooks());
        WorldStep world = WorldWiring.create(view);
        return AutonomyWiring.attach(b.withTeleOp(program, view).withSuperstructure(sup), view, world);
    }

    /** Makes the sim's inline worker here, so the planner and the path service post to the one {@code Robot} steps. */
    private static RobotHooks withSharedInlineWorker(RobotHooks b) {
        return b.worker == null && b.inlineRebuild ? b.withWorker(ComputeWorker.inline(MonotonicClock.INSTANCE)) : b;
    }

    public static Robot auto(Parts parts, Clock clock, KineticPort kinetic, RobotHooks base) {
        return new Robot(parts, clock, kinetic, autoHooks(parts, kinetic, base));
    }

    /**
     * The AUTO hooks over {@code base}, keeping its recorder, shot surfaces, worker, and carry. {@code parts} may be
     * null.
     */
    public static RobotHooks autoHooks(Parts parts, KineticPort kinetic, RobotHooks base) {
        TuningShadow view = new TuningShadow();
        RobotHooks b = withSharedInlineWorker(base != null ? base : new RobotHooks()).withTuning(view);
        return AutoWiring.hooks(parts, kinetic != null ? kinetic : KineticPort.NONE, b, WorldWiring.create(view));
    }
}
