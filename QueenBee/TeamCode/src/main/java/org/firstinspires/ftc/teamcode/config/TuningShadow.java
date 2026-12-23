package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.io.TuningInputs;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * A copy of the {@link QbTuning} values that changes only at step 3 of the loop. Kinetic writes the statics on its own
 * thread at any time; its listener calls {@link #bump()}, and the next {@link #diff} copies the changes in and logs them,
 * so the whole loop sees one set of values and replay ({@link #apply}) sees the same ones on the same loop.
 * Slots go by class name, then field name, one per value (a {@code double[]} takes one per element).
 */
public final class TuningShadow implements TuningView {
    /**
     * Added to every slot number in the log. It keeps the number of {@code DrivePath.LEG_SETTLE_S}, which recorded replay
     * files change mid-run, the same as when they were recorded.
     */
    static final int LOG_SLOT_OFFSET = 72;

    /** Kinetic's listener can run on two threads, so atomic. */
    private static final AtomicInteger CHANGES = new AtomicInteger();

    private final Field[] fields;
    private final String[] names;
    private final int[] elements;
    private final long[] shadow;
    private int seen;
    private boolean pending;

    /** Tells the loop a tunable changed (any thread). */
    public static void bump() {
        CHANGES.incrementAndGet();
    }

    public static int changeCount() {
        return CHANGES.get();
    }

    public TuningShadow() {
        this(QbTuning.class);
    }

    /** Copies every public static non-final field of {@code root}'s nested classes (tests pass their own root). */
    public TuningShadow(Class<?> root) {
        List<Field> f = new ArrayList<>();
        List<Integer> e = new ArrayList<>();
        Class<?>[] groups = root.getDeclaredClasses();
        Arrays.sort(groups, new Comparator<Class<?>>() {
            @Override
            public int compare(Class<?> a, Class<?> b) {
                return a.getName().compareTo(b.getName());
            }
        });
        for (Class<?> group : groups) {
            Field[] own = group.getDeclaredFields();
            Arrays.sort(own, new Comparator<Field>() {
                @Override
                public int compare(Field a, Field b) {
                    return a.getName().compareTo(b.getName());
                }
            });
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

    /**
     * Step 3: copies the changes since the last call into the shadow and into {@code out}. Past
     * {@link TuningInputs#CAPACITY} the rest wait for the next loop ({@code pending}).
     */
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

    /** Replay: writes the logged changes into {@link QbTuning} and the shadow. */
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

    /** The slot of {@code "Group.FIELD"} plus an array element; -1 if absent. Setup only. */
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

    /** The live value as raw bits. An element past the end of a replaced, shorter array keeps its last value. */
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
