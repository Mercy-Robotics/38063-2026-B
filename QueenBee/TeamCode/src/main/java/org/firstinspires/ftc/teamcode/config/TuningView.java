package org.firstinspires.ftc.teamcode.config;

/**
 * The tunables as copied at step 3. Kinetic can write {@link QbTuning} at any time, so loop code reads this view
 * instead of the fields. {@link Tunables} is the easy way to use it.
 */
public interface TuningView {
    /** The slot of {@code "Group.FIELD"} plus an array element; -1 if absent. Setup only. */
    int slotOf(String name, int element);

    double getDouble(int slot);

    /** {@code int} and {@code boolean} slots hold their raw value in the bits of the {@code double}. */
    default int getInt(int slot) {
        return (int) Double.doubleToRawLongBits(getDouble(slot));
    }

    default boolean getBoolean(int slot) {
        return Double.doubleToRawLongBits(getDouble(slot)) != 0L;
    }
}
