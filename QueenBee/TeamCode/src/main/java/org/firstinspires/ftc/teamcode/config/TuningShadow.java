package org.firstinspires.ftc.teamcode.config;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import org.firstinspires.ftc.teamcode.io.TuningInputs;

/**
 * The tuning shadow (ARCHITECTURE.md 13, 15; KINETIC-PLAN.md 3 rule 3 and 5; G15): one primitive slot per {@link QbTuning}
 * field (arrays element by element), built once by reflection at construction. Kinetic changes a tunable on its own
 * thread at any moment, so <b>loop logic reads the shadow, never the live static</b> (through {@link TuningView},
 * {@code RobotState.tuning}): the listener only calls {@link #bump()}, step 3 runs {@link #diff} when that counter moved,
 * and the shadow changes only there, on the loop whose {@link TuningInputs} log the change (step 4). A value Kinetic
 * writes after step 3 is used from the next loop, the loop that logs it; changes past {@link TuningInputs#CAPACITY} stay
 * out of the shadow until the loop that logs them. Replay writes the logged changes back with {@link #apply} at the same
 * loop, so robot and replay read the same values on every loop.
 * <p>
 * KINETIC-GAP G23: remove when a Kinetic pin applies tunable changes at a loop boundary with a sequence number (the
 * counter, {@link #bump()}, and this per-loop copy are the team's adapter; KINETIC-PLAN.md 25).
 * <p>
 * {@code config} stays pure: it cannot name Kinetic's listener type, so {@code kinetic/KineticSetup} (HARDWARE)
 * registers a listener that calls {@link #bump()}. Slot order is fixed (nested classes, then fields, by name), so a log
 * slot index means the same field in every run of the same build. A diff reads primitives through cached
 * {@link Field}s and allocates nothing.
 */
public final class TuningShadow implements TuningView {
    /** Bumped by Kinetic's tunable listener (its reader or broadcaster thread, so atomic: no lost bump). */
    private static final AtomicInteger CHANGES = new AtomicInteger();

    private static final int DOUBLE = 0;
    private static final int INT = 1;
    private static final int LONG = 2;
    private static final int BOOLEAN = 3;
    private static final int DOUBLE_ARRAY = 4;
    private static final int DOUBLE_ARRAY_2D = 5;
    private static final int INT_ARRAY = 6;

    private final Field[] fields;
    private final int[] fieldType;
    private final String[] fieldNames;
    private final int[] slotField;
    private final int[] slotI;
    private final int[] slotJ;
    private final long[] shadow;
    private final int unsupported;
    private int seen;
    private boolean pending;

    /** Tells the loop a tunable changed (Kinetic's listener calls it; any thread). */
    public static void bump() {
        CHANGES.incrementAndGet();
    }

    /** The change counter (diagnostics and tests). */
    public static int changeCount() {
        return CHANGES.get();
    }

    /** The shadow of {@link QbTuning}. */
    public TuningShadow() {
        this(QbTuning.class);
    }

    /** The shadow of every public static non-final field of {@code root}'s nested classes (tests pass their own). */
    public TuningShadow(Class<?> root) {
        List<Field> found = new ArrayList<>();
        int skipped = collect(root, found);
        unsupported = skipped;
        fields = found.toArray(new Field[0]);
        fieldType = new int[fields.length];
        fieldNames = new String[fields.length];
        List<int[]> slots = new ArrayList<>();
        for (int f = 0; f < fields.length; f++) {
            fieldType[f] = typeOf(fields[f].getType());
            fieldNames[f] = fields[f].getDeclaringClass().getSimpleName() + "." + fields[f].getName();
            Object v = get(fields[f]);
            switch (fieldType[f]) {
                case DOUBLE_ARRAY:
                    for (int i = 0; i < ((double[]) v).length; i++) {
                        slots.add(new int[]{f, i, 0});
                    }
                    break;
                case INT_ARRAY:
                    for (int i = 0; i < ((int[]) v).length; i++) {
                        slots.add(new int[]{f, i, 0});
                    }
                    break;
                case DOUBLE_ARRAY_2D:
                    double[][] a = (double[][]) v;
                    for (int i = 0; i < a.length; i++) {
                        for (int j = 0; j < a[i].length; j++) {
                            slots.add(new int[]{f, i, j});
                        }
                    }
                    break;
                default:
                    slots.add(new int[]{f, 0, 0});
            }
        }
        slotField = new int[slots.size()];
        slotI = new int[slots.size()];
        slotJ = new int[slots.size()];
        shadow = new long[slots.size()];
        for (int s = 0; s < slots.size(); s++) {
            slotField[s] = slots.get(s)[0];
            slotI[s] = slots.get(s)[1];
            slotJ[s] = slots.get(s)[2];
            shadow[s] = live(s);
        }
        seen = CHANGES.get();
    }

    /**
     * Step 3: when the change counter moved (or changes were left over), writes this loop's changes into {@code out}
     * (at most {@link TuningInputs#CAPACITY}; the rest wait for the next loop with {@code pending} set) and updates the
     * shadow. Otherwise {@code out.count} is 0 and nothing is read.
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
            out.slot[out.count] = s;
            out.bits[out.count] = v;
            out.count++;
        }
        out.pending = pending;
    }

    /** Next {@link #diff} scans even if the counter did not move (a new OpMode, a test). */
    public void forceScan() {
        pending = true;
    }

    /** Replay: writes the logged changes into {@link QbTuning} (and the shadow), so the loop sees the same values. */
    public void apply(TuningInputs in) {
        int n = Math.min(in.count, TuningInputs.CAPACITY);
        for (int k = 0; k < n; k++) {
            int s = in.slot[k];
            if (s < 0 || s >= shadow.length) {
                continue;
            }
            write(s, in.bits[k]);
            shadow[s] = in.bits[k];
        }
    }

    /** The step-3 value of a {@code double} slot (the shadow, never the live static). */
    @Override
    public double getDouble(int slot) {
        return Double.longBitsToDouble(shadow[slot]);
    }

    /** Slots (one per scalar field, one per array element). */
    public int slotCount() {
        return shadow.length;
    }

    /** Fields shadowed. */
    public int fieldCount() {
        return fields.length;
    }

    /** "Nested.FIELD" of field {@code f}. */
    public String fieldName(int f) {
        return fieldNames[f];
    }

    /** The field index of slot {@code s}. */
    public int fieldOfSlot(int s) {
        return slotField[s];
    }

    /** Fields of a type the shadow cannot hold (none in QbTuning; {@code TuningShadowTest} checks). */
    public int unsupported() {
        return unsupported;
    }

    /** The first slot of a field ("Nested.FIELD"), plus the element offset; -1 if absent. Not for the loop path. */
    @Override
    public int slotOf(String name, int element) {
        for (int s = 0; s < slotField.length; s++) {
            if (fieldNames[slotField[s]].equals(name)) {
                return s + element < slotField.length && slotField[s + element] == slotField[s] ? s + element : -1;
            }
        }
        return -1;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static int collect(Class<?> c, List<Field> out) {
        int skipped = 0;
        Class<?>[] nested = c.getDeclaredClasses();
        Arrays.sort(nested, new Comparator<Class<?>>() {
            @Override
            public int compare(Class<?> a, Class<?> b) {
                return a.getName().compareTo(b.getName());
            }
        });
        Field[] own = c.getDeclaredFields();
        Arrays.sort(own, new Comparator<Field>() {
            @Override
            public int compare(Field a, Field b) {
                return a.getName().compareTo(b.getName());
            }
        });
        for (Field f : own) {
            int m = f.getModifiers();
            if (!Modifier.isStatic(m) || Modifier.isFinal(m) || !Modifier.isPublic(m) || f.isSynthetic()) {
                continue;
            }
            if (typeOf(f.getType()) < 0) {
                skipped++;
                continue;
            }
            out.add(f);
        }
        for (Class<?> n : nested) {
            skipped += collect(n, out);
        }
        return skipped;
    }

    private static int typeOf(Class<?> t) {
        if (t == double.class) {
            return DOUBLE;
        } else if (t == int.class) {
            return INT;
        } else if (t == long.class) {
            return LONG;
        } else if (t == boolean.class) {
            return BOOLEAN;
        } else if (t == double[].class) {
            return DOUBLE_ARRAY;
        } else if (t == double[][].class) {
            return DOUBLE_ARRAY_2D;
        } else if (t == int[].class) {
            return INT_ARRAY;
        }
        return -1;
    }

    private static Object get(Field f) {
        try {
            return f.get(null);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    /** The live value of slot {@code s} as raw bits; an element outside a live array that shrank reads as the shadow. */
    private long live(int s) {
        Field f = fields[slotField[s]];
        try {
            switch (fieldType[slotField[s]]) {
                case DOUBLE:
                    return Double.doubleToRawLongBits(f.getDouble(null));
                case INT:
                    return f.getInt(null);
                case LONG:
                    return f.getLong(null);
                case BOOLEAN:
                    return f.getBoolean(null) ? 1L : 0L;
                case DOUBLE_ARRAY: {
                    double[] a = (double[]) f.get(null);
                    return a != null && slotI[s] < a.length ? Double.doubleToRawLongBits(a[slotI[s]]) : shadowOr(s);
                }
                case INT_ARRAY: {
                    int[] a = (int[]) f.get(null);
                    return a != null && slotI[s] < a.length ? a[slotI[s]] : shadowOr(s);
                }
                default: {
                    double[][] a = (double[][]) f.get(null);
                    return a != null && slotI[s] < a.length && a[slotI[s]] != null && slotJ[s] < a[slotI[s]].length
                            ? Double.doubleToRawLongBits(a[slotI[s]][slotJ[s]]) : shadowOr(s);
                }
            }
        } catch (IllegalAccessException e) {
            return shadowOr(s);
        }
    }

    private long shadowOr(int s) {
        return shadow == null ? 0L : shadow[s];
    }

    private void write(int s, long bits) {
        Field f = fields[slotField[s]];
        try {
            switch (fieldType[slotField[s]]) {
                case DOUBLE:
                    f.setDouble(null, Double.longBitsToDouble(bits));
                    break;
                case INT:
                    f.setInt(null, (int) bits);
                    break;
                case LONG:
                    f.setLong(null, bits);
                    break;
                case BOOLEAN:
                    f.setBoolean(null, bits != 0L);
                    break;
                case DOUBLE_ARRAY: {
                    double[] a = (double[]) f.get(null);
                    if (a != null && slotI[s] < a.length) {
                        a[slotI[s]] = Double.longBitsToDouble(bits);
                    }
                    break;
                }
                case INT_ARRAY: {
                    int[] a = (int[]) f.get(null);
                    if (a != null && slotI[s] < a.length) {
                        a[slotI[s]] = (int) bits;
                    }
                    break;
                }
                default: {
                    double[][] a = (double[][]) f.get(null);
                    if (a != null && slotI[s] < a.length && a[slotI[s]] != null && slotJ[s] < a[slotI[s]].length) {
                        a[slotI[s]][slotJ[s]] = Double.longBitsToDouble(bits);
                    }
                }
            }
        } catch (IllegalAccessException e) {
            // a field that cannot be written is left as it is (never on QbTuning's public fields)
        }
    }
}
