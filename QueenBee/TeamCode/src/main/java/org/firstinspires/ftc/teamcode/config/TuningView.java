package org.firstinspires.ftc.teamcode.config;

/**
 * The loop's read-only view of the tunables: the values {@link TuningShadow} took at step 3. Kinetic can write the
 * {@link QbTuning} statics at any time, so loop code reads this instead. Look a slot up once at setup, then read it.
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
