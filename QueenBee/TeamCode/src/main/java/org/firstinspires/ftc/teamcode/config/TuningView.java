package org.firstinspires.ftc.teamcode.config;

/**
 * The loop's read-only view of the tunables (KINETIC-PLAN.md 3 rule 3; ARCHITECTURE.md 25.2 item 3): the values
 * {@link TuningShadow} took at step 3 (or, in replay, wrote from the log at step 3). Kinetic writes the {@link QbTuning}
 * statics on its own thread at any time, so loop logic never reads a non-final {@code QbTuning} field directly; it reads
 * this view, which changes only at step 3, on the same loop the change is logged. Setup code (a constructor, a builder run
 * once at INIT) may still read {@code QbTuning} ({@code ArchitectureTest.loopLogicReadsTunablesOnlyThroughTheView}).
 * <p>
 * Look a slot up once ({@link #slotOf}, setup only), then read it every loop ({@link #getDouble}, allocation-free).
 */
public interface TuningView {
    /** The slot of {@code "Nested.FIELD"} plus an array element offset; -1 if absent. Not for the loop path. */
    int slotOf(String name, int element);

    /** The step-3 value of a {@code double} slot. */
    double getDouble(int slot);
}
