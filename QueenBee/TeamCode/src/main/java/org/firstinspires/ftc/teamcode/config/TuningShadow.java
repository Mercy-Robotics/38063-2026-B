package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.io.TuningInputs;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * The copy of {@link QbTuning} that the loop reads. Kinetic writes the fields from its own threads, and its listener
 * only calls {@link #bump}. Step 3 copies the changes ({@link #diff}) and logs them, so a replay ({@link #apply}) sees
 * the same values on the same loop.
 */
public final class TuningShadow implements TuningView {
    /** Added to every slot number in the log, so that recorded replay files keep their slot numbers. */
    static final int LOG_SLOT_OFFSET = 72;

    /** Kinetic's listener can run on two threads. */
    private static final AtomicInteger CHANGES = new AtomicInteger();

    private final Field[] fields;
    private final String[] names;
    private final int[] elements;
    private final long[] shadow;
    private int seen;
    private boolean pending;

    /** Any thread. */
    public static void bump() {
        CHANGES.incrementAndGet();
    }

    /** The INIT key for {@code Pit.DISABLE_FLOWER_CHECK}. It holds for every later OpMode until the app restarts. */
    public static void toggleFlowerCheck() {
        QbTuning.Pit.DISABLE_FLOWER_CHECK = !QbTuning.Pit.DISABLE_FLOWER_CHECK;
        bump();
    }

    /** Practice's fitted shot values for one piece. Like a Kinetic edit, they hold until the app restarts. */
    public static void setShotFit(boolean nectar, double eta0, double dalphaDeg) {
        if (!Double.isFinite(eta0) || !Double.isFinite(dalphaDeg)) {
            return;
        }
        double eta = Math.max(0.5, Math.min(1.0, eta0));
        double deg = Math.max(-5.0, Math.min(5.0, dalphaDeg));
        if (nectar) {
            QbTuning.Shot.ETA0_NECTAR = eta;
            QbTuning.Shot.DALPHA_NECTAR_DEG = deg;
        } else {
            QbTuning.Shot.ETA0_POLLEN = eta;
            QbTuning.Shot.DALPHA_POLLEN_DEG = deg;
        }
        bump();
    }

    public static int changeCount() {
        return CHANGES.get();
    }

    public TuningShadow() {
        this(QbTuning.class);
    }

    /** Slots are ordered by group name, then field name. */
    public TuningShadow(Class<?> root) {
        List<Field> f = new ArrayList<>();
        List<Integer> e = new ArrayList<>();
        Class<?>[] groups = root.getDeclaredClasses();
        Arrays.sort(groups, (a, b) -> a.getName().compareTo(b.getName()));
        for (Class<?> group : groups) {
            Field[] own = group.getDeclaredFields();
            Arrays.sort(own, (a, b) -> a.getName().compareTo(b.getName()));
            for (Field x : own) {
                int m = x.getModifiers();
                if (Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m) && !x.isSynthetic()) {
                    for (int i = 0; i < length(x); i++) {
                        f.add(x);
                        e.add(i);
                    }
                }
            }
        }
        fields = f.toArray(new Field[0]);
        names = new String[fields.length];
        elements = new int[fields.length];
        shadow = new long[fields.length];
        for (int s = 0; s < fields.length; s++) {
            names[s] = fields[s].getDeclaringClass().getSimpleName() + "." + fields[s].getName();
            elements[s] = e.get(s);
            shadow[s] = live(s);
        }
        seen = CHANGES.get();
    }

    /** Step 3. Past {@link TuningInputs#CAPACITY} the rest wait for the next loop. */
    public void diff(TuningInputs out) {
        out.count = 0;
        out.pending = false;
        int c = CHANGES.get();
        if (c == seen && !pending) {
            return;
        }
        seen = c;
        pending = false;
        for (int s = 0; s < shadow.length; s++) {
            long v = live(s);
            if (v == shadow[s]) {
                continue;
            }
            if (out.count >= TuningInputs.CAPACITY) {
                pending = true;
                break;
            }
            shadow[s] = v;
            out.slot[out.count] = s + LOG_SLOT_OFFSET;
            out.bits[out.count] = v;
            out.count++;
        }
        out.pending = pending;
    }

    /** Replay. */
    public void apply(TuningInputs in) {
        int n = Math.min(in.count, TuningInputs.CAPACITY);
        for (int k = 0; k < n; k++) {
            int s = in.slot[k] - LOG_SLOT_OFFSET;
            if (s >= 0 && s < shadow.length) {
                write(s, in.bits[k]);
                shadow[s] = in.bits[k];
            }
        }
    }

    @Override
    public double getDouble(int slot) {
        return Double.longBitsToDouble(shadow[slot]);
    }

    public int slotCount() {
        return shadow.length;
    }

    @Override
    public int slotOf(String name, int element) {
        for (int s = 0; s < names.length; s++) {
            if (elements[s] == element && names[s].equals(name)) {
                return s;
            }
        }
        return -1;
    }

    private static int length(Field f) {
        Class<?> t = f.getType();
        if (t == double[].class) {
            try {
                return ((double[]) f.get(null)).length;
            } catch (IllegalAccessException e) {
                throw new IllegalStateException(e);
            }
        }
        if (t != double.class && t != int.class && t != boolean.class) {
            throw new IllegalStateException("unsupported tunable type: " + f);
        }
        return 1;
    }

    /** Raw bits. An element past the end of a replaced, shorter array keeps its last value. */
    private long live(int s) {
        Field f = fields[s];
        Class<?> t = f.getType();
        try {
            if (t == double.class) {
                return Double.doubleToRawLongBits(f.getDouble(null));
            } else if (t == int.class) {
                return f.getInt(null);
            } else if (t == boolean.class) {
                return f.getBoolean(null) ? 1L : 0L;
            }
            double[] a = (double[]) f.get(null);
            return a != null && elements[s] < a.length ? Double.doubleToRawLongBits(a[elements[s]]) : shadow[s];
        } catch (IllegalAccessException e) {
            return shadow[s];
        }
    }

    private void write(int s, long bits) {
        Field f = fields[s];
        Class<?> t = f.getType();
        try {
            if (t == double.class) {
                f.setDouble(null, Double.longBitsToDouble(bits));
            } else if (t == int.class) {
                f.setInt(null, (int) bits);
            } else if (t == boolean.class) {
                f.setBoolean(null, bits != 0L);
            } else {
                double[] a = (double[]) f.get(null);
                if (a != null && elements[s] < a.length) {
                    a[elements[s]] = Double.longBitsToDouble(bits);
                }
            }
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }
}
