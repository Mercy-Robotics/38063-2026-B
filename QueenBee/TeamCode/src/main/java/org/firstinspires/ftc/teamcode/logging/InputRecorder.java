package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * What {@code Robot} calls at step 4 (every input, before fusion) and step 14 (every output) (ARCHITECTURE.md 5.1, 15).
 * LOG's {@code InputLog} implements it with the preallocated ring; M1's default is {@link #NONE}. An implementation
 * never blocks the loop (on an SD stall it drops and counts).
 */
public interface InputRecorder {
    void recordInputs(LoopContext ctx, Inputs in);

    void recordOutputs(LoopContext ctx, Outputs out);

    /**
     * Step 14, just before {@link #recordOutputs}: the diagnostics of this loop that are not inputs or outputs, the slow
     * write the write step ran and the latest {@code LoopTimer} overrun record (ARCHITECTURE.md 5.6, 5.7). {@code timer} is
     * null once the loop timer turned off. Read only (G24: logging may read them; no decision does). Default: nothing.
     */
    default void recordDiagnostics(LoopTimer timer, SlowWriteQueue slowWrites) {
    }

    /**
     * Step 14, just before {@link #recordOutputs}: the shot step's answer and fire-gate record of this loop (M4; logged
     * every loop for review, recomputed by replay). Default: nothing.
     */
    default void recordShot(ShotSolution solution, FireReasons fire) {
    }

    /**
     * One short line for the {@code QB-AUTO} text channel (LOCALIZATION.md 6.6.8: the localization events, about 15 a
     * match). The caller passes a string built once; it is not copied. Default: dropped.
     */
    default void qbAuto(String line) {
    }

    /** Records nothing. */
    InputRecorder NONE = new InputRecorder() {
        @Override
        public void recordInputs(LoopContext ctx, Inputs in) {
        }

        @Override
        public void recordOutputs(LoopContext ctx, Outputs out) {
        }
    };
}
