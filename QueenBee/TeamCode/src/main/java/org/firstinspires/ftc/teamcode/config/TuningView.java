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

    /**
     * The step-3 value of an {@code int} slot. {@link TuningShadow} keeps {@code int} and {@code boolean} slots as their raw
     * value in the {@code double}'s bits, so they decode here (M3 CORE handoff). Allocation-free.
     */
    default int getInt(int slot) {
        return (int) Double.doubleToRawLongBits(getDouble(slot));
    }

    /** The step-3 value of a {@code boolean} slot (raw bits 1 or 0, as {@link #getInt}). Allocation-free. */
    default boolean getBoolean(int slot) {
        return Double.doubleToRawLongBits(getDouble(slot)) != 0L;
    }
}
