package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * Step 7 of the loop (ARCHITECTURE.md 5.1): what the driver or the AUTO executor wants this loop. TeleOp's
 * {@code config/Bindings} and AUTO's {@code TaskExecutor} implement it (M5, M6); M1 runs {@link #NONE}. It reads the
 * logged inputs and the loop time only, and keeps its result for the later steps (core is pure, so it cannot name the
 * root {@code RobotState}; the production wiring hands its result on).
 */
public interface IntentSource {
    void update(Inputs in, LoopContext ctx);

    /** No intent (M1 default). */
    IntentSource NONE = new IntentSource() {
        @Override
        public void update(Inputs in, LoopContext ctx) {
        }
    };
}
