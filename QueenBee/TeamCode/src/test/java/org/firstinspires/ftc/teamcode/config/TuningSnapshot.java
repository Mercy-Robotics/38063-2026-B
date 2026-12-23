package org.firstinspires.ftc.teamcode.config;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

/** Saves every {@link QbTuning} value so a test can put the defaults back. */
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
            } else {
                try {
                    f.set(null, copy(want));
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException(e);
                }
            }
        }
    }

    private static Object get(Field f) {
        try {
            return f.get(null);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private static Object copy(Object v) {
        return v instanceof double[] ? ((double[]) v).clone() : v;
    }
}
