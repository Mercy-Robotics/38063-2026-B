package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;

/**
 * Perception to the world model, run once a loop after the game model. It reads only the logged inputs and this loop's
 * {@link RobotState}, so replay recomputes it, and it never commands a mechanism. No allocation per loop.
 */
public interface WorldStep {
    void update(Inputs in, RobotState state, LoopContext ctx);

    /** The world as of the last {@link #update}. The same object every call. */
    WorldView view();

    /** Writes the webcam outputs this world wants into {@code outCam}, after the safe defaults. Changes no world state. */
    default void webcamRequest(Inputs in, RobotState state, WebcamOutputs outCam) {
    }

    /** Connects localization's HIVE tilt model; once, after the robot is built. */
    default void attachHives(HiveModel hives) {
    }

    /** AUTO, every loop: what it did at the FLOWERs, for TeleOp. */
    default void writeCarry(FlowerBelief.Carry c, long nowNs) {
        c.clear();
    }

    /** No world model: an empty world. */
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
