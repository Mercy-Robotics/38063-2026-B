package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;

/**
 * Loop step 6, after the game model (AUTONOMY.md 3): perception to the world model. It reads only the logged inputs,
 * this loop's {@link RobotState} (pose from step 5), and the loop context, and updates its own state; it never commands
 * anything. Bounded work, zero allocation per loop ({@code WorldZeroAllocTest}). {@code Robot} calls it through
 * {@code RobotHooks.world}. Contract file: only the integrator changes it.
 */
public interface WorldStep {
    void update(Inputs in, RobotState state, LoopContext ctx);

    /** The world as of the last {@link #update}. The same object every call. */
    WorldView view();

    /**
     * The webcam outputs this world wants this loop (AUTONOMY.md 5.3), written into {@code outCam} after the safe
     * defaults and before the webcam's outputs are applied. Changes no world state. Default: leaves the outputs as they
     * are. Allocation-free.
     */
    default void webcamRequest(Inputs in, RobotState state, WebcamOutputs outCam) {
    }

    /** Connects localization's HIVE tilt model (setup, once, after the robot is built). Default: ignored. */
    default void attachHives(HiveModel hives) {
    }

    /** No world model: an empty world (nothing seen, P0 partner, every FLOWER FULL). */
    WorldStep NONE = new WorldStep() {
        private final WorldTable empty = new WorldTable();

        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx) {
        }

        @Override
        public WorldView view() {
            return empty;
        }
    };
}
