package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/** What {@code Robot} calls at step 4 (every input) and step 14 (every output). Never blocks the loop. */
public interface InputRecorder {
    void recordInputs(LoopContext ctx, Inputs in);

    void recordOutputs(LoopContext ctx, Outputs out);

    /**
     * Step 14, before {@link #recordOutputs}: the slow write this loop ran and the latest overrun record ({@code timer} is
     * null once the loop timer turned off).
     */
    default void recordDiagnostics(LoopTimer timer, SlowWriteQueue slowWrites) {
    }

    /** Step 14, before {@link #recordOutputs}: the shot step's answer and fire-gate record, for review. */
    default void recordShot(ShotSolution solution, FireReasons fire) {
    }

    /** One line for the {@code QB-AUTO} text channel; the string is kept, not copied. */
    default void qbAuto(String line) {
    }

    InputRecorder NONE = new InputRecorder() {
        @Override
        public void recordInputs(LoopContext ctx, Inputs in) {
        }

        @Override
        public void recordOutputs(LoopContext ctx, Outputs out) {
        }
    };
}
