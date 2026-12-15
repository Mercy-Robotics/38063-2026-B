package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * A {@link TuningView} over the {@code QbTuning} defaults with per-name overrides (tests only): {@link #set} and
 * {@link #setBoolean} change one slot without touching the live statics.
 */
public final class TestView implements TuningView {
    private final TuningShadow base = new TuningShadow();
    private final double[] override = new double[base.slotCount()];
    private final boolean[] has = new boolean[base.slotCount()];

    @Override
    public int slotOf(String name, int element) {
        return base.slotOf(name, element);
    }

    @Override
    public double getDouble(int slot) {
        return has[slot] ? override[slot] : base.getDouble(slot);
    }

    /** Overrides a double tunable ("Nested.FIELD"). */
    public TestView set(String name, double v) {
        int s = slot(name);
        override[s] = v;
        has[s] = true;
        return this;
    }

    /** Overrides a boolean tunable (raw bits 1 or 0, as the shadow stores it). */
    public TestView setBoolean(String name, boolean v) {
        int s = slot(name);
        override[s] = Double.longBitsToDouble(v ? 1L : 0L);
        has[s] = true;
        return this;
    }

    private int slot(String name) {
        int s = base.slotOf(name, 0);
        if (s < 0) {
            throw new IllegalArgumentException("no tunable " + name);
        }
        return s;
    }
}
