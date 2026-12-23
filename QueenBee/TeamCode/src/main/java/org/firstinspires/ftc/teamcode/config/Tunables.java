package org.firstinspires.ftc.teamcode.config;

/** One class's {@code double} tunables by name. A name the view lacks reads as the caller's fallback. */
public final class Tunables {
    private final String[] names;
    private final int[] slots;
    private TuningView view;

    /** Names are {@code "Group.FIELD"}, as in {@link QbTuning}. */
    public Tunables(String... names) {
        this.names = names;
        slots = new int[names.length];
    }

    /** Call each loop before the reads. Looks the slots up only when the view changes; false with no view. */
    public boolean use(TuningView v) {
        if (v == null) {
            return false;
        }
        if (v != view) {
            for (int i = 0; i < slots.length; i++) {
                slots[i] = v.slotOf(names[i], 0);
            }
            view = v;
        }
        return true;
    }

    public double get(int i, double fallback) {
        if (slots[i] < 0) {
            return fallback;
        }
        double d = view.getDouble(slots[i]);
        return Double.isNaN(d) ? fallback : d;
    }

    public int getInt(int i, int fallback) {
        return slots[i] < 0 ? fallback : view.getInt(slots[i]);
    }

    public boolean getBoolean(int i, boolean fallback) {
        return slots[i] < 0 ? fallback : view.getBoolean(slots[i]);
    }
}
