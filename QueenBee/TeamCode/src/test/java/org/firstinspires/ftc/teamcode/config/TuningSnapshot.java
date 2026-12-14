package org.firstinspires.ftc.teamcode.config;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

/**
 * Every {@link QbTuning} tunable's value, taken and put back (test helper). A golden run changes a tunable on purpose,
 * and replay writes the logged changes into {@code QbTuning} ({@code TuningShadow.apply}); both restore the values
 * afterwards so the next test starts from the defaults. Arrays are copied element by element.
 */
public final class TuningSnapshot {
    private final List<Field> fields = new ArrayList<>();
    private final List<Object> values = new ArrayList<>();

    private TuningSnapshot() {
    }

    /** The values now. */
    public static TuningSnapshot take() {
        TuningSnapshot s = new TuningSnapshot();
        s.collect(QbTuning.class);
        return s;
    }

    private void collect(Class<?> c) {
        for (Field f : c.getDeclaredFields()) {
            int m = f.getModifiers();
            if (!Modifier.isStatic(m) || Modifier.isFinal(m) || !Modifier.isPublic(m) || f.isSynthetic()) {
                continue;
            }
            fields.add(f);
            values.add(copy(get(f)));
        }
        for (Class<?> n : c.getDeclaredClasses()) {
            collect(n);
        }
    }

    /** Puts every value back. */
    public void restore() {
        for (int i = 0; i < fields.size(); i++) {
            Field f = fields.get(i);
            Object want = values.get(i);
            Object now = get(f);
            if (want instanceof double[] && now instanceof double[]
                    && ((double[]) want).length == ((double[]) now).length) {
                System.arraycopy(want, 0, now, 0, ((double[]) want).length); // in place: holders keep their array
            } else if (want instanceof int[] && now instanceof int[] && ((int[]) want).length == ((int[]) now).length) {
                System.arraycopy(want, 0, now, 0, ((int[]) want).length);
            } else if (want instanceof double[][] && now instanceof double[][] && sameShape((double[][]) want,
                    (double[][]) now)) {
                for (int r = 0; r < ((double[][]) want).length; r++) {
                    System.arraycopy(((double[][]) want)[r], 0, ((double[][]) now)[r], 0, ((double[][]) want)[r].length);
                }
            } else {
                try {
                    f.set(null, copy(want));
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException(e);
                }
            }
        }
    }

    private static boolean sameShape(double[][] a, double[][] b) {
        if (a.length != b.length) {
            return false;
        }
        for (int i = 0; i < a.length; i++) {
            if (a[i].length != b[i].length) {
                return false;
            }
        }
        return true;
    }

    private static Object get(Field f) {
        try {
            return f.get(null);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private static Object copy(Object v) {
        if (v instanceof double[]) {
            return ((double[]) v).clone();
        }
        if (v instanceof int[]) {
            return ((int[]) v).clone();
        }
        if (v instanceof double[][]) {
            double[][] a = (double[][]) v;
            double[][] out = new double[a.length][];
            for (int i = 0; i < a.length; i++) {
                out[i] = a[i].clone();
            }
            return out;
        }
        return v;
    }
}
