package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.1, M1-PLAN.md 3.2 (G10): every io {@code XxxInputs} and {@code XxxOutputs} (and the {@code Inputs} and
 * {@code Outputs} aggregates) writes and reads every declared instance field: each field is set to a value unlike its
 * default (counts at their maximum, so no array tail is dropped), written to a {@link LogRecord}, read into a fresh
 * object, and compared bit for bit. A field added without its write/read line fails here. Reflection is used by the test
 * only; the classes have none.
 */
public class InputsRoundTripTest {
    /** Int fields that are element counts: set to the class's MAX_ or CAPACITY constant. */
    private static final List<String> COUNT_FIELDS = Arrays.asList("count", "tagCount", "channels");

    @Test
    public void everyInputsAndOutputsClassRoundTripsEveryField() throws Exception {
        List<String> bad = new ArrayList<>();
        int classes = 0;
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!f.pkg.equals("io") || !f.name.matches("\\w+(Inputs|Outputs)")) {
                continue;
            }
            Class<?> c = Class.forName(f.className());
            if (c.isInterface() || Modifier.isAbstract(c.getModifiers())) {
                continue;
            }
            classes++;
            String why = roundTrip(c);
            if (why != null) {
                bad.add(f.rel + ": " + why);
            }
        }
        assertTrue("io Inputs and Outputs classes found: " + classes, classes >= 30);
        if (!bad.isEmpty()) {
            fail(bad.size() + " class(es) lose fields in the log\n  " + String.join("\n  ", bad));
        }
    }

    @Test
    public void theAggregatesHoldEveryGroup() throws Exception {
        assertEquals(null, roundTrip(Inputs.class));
        assertEquals(null, roundTrip(Outputs.class));
        Inputs in = new Inputs();
        for (int g = 0; g < Inputs.GROUPS; g++) {
            assertTrue(in.group(g) != null);
        }
    }

    /** M3 G2 and G4 by name: the fast heading request and the Pinpoint reset counter are logged. */
    @Test
    public void theM3FieldsAreLogged() {
        org.firstinspires.ftc.teamcode.io.OdometryInputs o = new org.firstinspires.ftc.teamcode.io.OdometryInputs();
        o.resetCount = 7;
        LogRecord r = new LogRecord();
        o.write(r);
        r.flip();
        org.firstinspires.ftc.teamcode.io.OdometryInputs o2 = new org.firstinspires.ftc.teamcode.io.OdometryInputs();
        o2.read(r);
        assertEquals(7, o2.resetCount);
        org.firstinspires.ftc.teamcode.io.ImuOutputs i = new org.firstinspires.ftc.teamcode.io.ImuOutputs();
        i.fastHeading = true;
        r.clear();
        i.write(r);
        r.flip();
        org.firstinspires.ftc.teamcode.io.ImuOutputs i2 = new org.firstinspires.ftc.teamcode.io.ImuOutputs();
        i2.read(r);
        assertTrue(i2.fastHeading);
        i2.safe();
        assertFalse("fastHeading is a per-loop request", i2.fastHeading);
    }

    /** M4-PLAN.md 3.4: the worker's shot-surface rebuild state is logged (a replay rebuilds the surface on a swap). */
    @Test
    public void theM4SurfaceFieldsAreLogged() {
        org.firstinspires.ftc.teamcode.io.WorkerInputs w = new org.firstinspires.ftc.teamcode.io.WorkerInputs();
        assertEquals(-1, w.surfacePiece);
        w.surfaceJobSeq = 12345678901L;
        w.surfacePiece = 1;
        w.surfaceInputHash = 0x0123456789abcdefL;
        w.surfaceContentCrc = 0x89abcdef;
        w.surfaceSwapped = true;
        w.surfaceRowsDone = 71;
        LogRecord r = new LogRecord();
        w.write(r);
        r.flip();
        org.firstinspires.ftc.teamcode.io.WorkerInputs w2 = new org.firstinspires.ftc.teamcode.io.WorkerInputs();
        w2.read(r);
        assertEquals(12345678901L, w2.surfaceJobSeq);
        assertEquals(1, w2.surfacePiece);
        assertEquals(0x0123456789abcdefL, w2.surfaceInputHash);
        assertEquals(0x89abcdef, w2.surfaceContentCrc);
        assertTrue(w2.surfaceSwapped);
        assertEquals(71, w2.surfaceRowsDone);
    }

    /**
     * M5-PLAN.md 3.3 (G19): the shovel's limp output is logged, defaults to a powered servo, and {@code safe()} never
     * turns a servo limp or back on by itself (the shovel owner decides both).
     */
    @Test
    public void theM5ShovelLimpFieldIsLogged() throws Exception {
        org.firstinspires.ftc.teamcode.io.ShovelOutputs s = new org.firstinspires.ftc.teamcode.io.ShovelOutputs();
        assertTrue("powered by default", s.pwmEnabled);
        s.commanded = true;
        s.positionCmd = 0.25;
        s.pwmEnabled = false;
        LogRecord r = new LogRecord();
        s.write(r);
        r.flip();
        org.firstinspires.ftc.teamcode.io.ShovelOutputs s2 = new org.firstinspires.ftc.teamcode.io.ShovelOutputs();
        s2.read(r);
        assertFalse(s2.pwmEnabled);
        assertTrue(s2.commanded);
        assertEquals(0.25, s2.positionCmd, 0.0);
        assertEquals(null, roundTrip(org.firstinspires.ftc.teamcode.io.ShovelOutputs.class));
        s2.safe();
        assertFalse(s2.commanded);
        assertTrue("the safe default is no limp request (a limp shovel stays limp until commanded)", s2.pwmEnabled);
    }

    @Test
    public void theRoundTripCatchesAMissingField() throws Exception {
        assertNotEquals(null, roundTrip(Lossy.class));
    }

    /** A class whose read skips a field: the round trip must say so. */
    public static final class Lossy {
        public double kept;
        public double lost;

        public void write(LogRecord r) {
            r.putDouble(kept);
            r.putDouble(lost);
        }

        public void read(LogRecord r) {
            kept = r.getDouble();
            r.getDouble();
        }
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    /** Null when every field survives; otherwise what was lost. */
    static String roundTrip(Class<?> c) throws Exception {
        Object a = c.getDeclaredConstructor().newInstance();
        Object fresh = c.getDeclaredConstructor().newInstance();
        fill(a, fresh, new int[] {1});
        Method write = c.getMethod("write", LogRecord.class);
        Method read = c.getMethod("read", LogRecord.class);
        LogRecord r = new LogRecord();
        r.clear();
        write.invoke(a, r);
        assertFalse(c.getSimpleName() + " overflowed the record", r.overflowed());
        int written = r.position();
        r.flip();
        Object b = c.getDeclaredConstructor().newInstance();
        read.invoke(b, r);
        if (r.underflowed()) {
            return "read past the end of what write wrote";
        }
        if (r.position() != written) {
            return "read " + r.position() + " bytes of the " + written + " write wrote";
        }
        return diff(a, b, c.getSimpleName());
    }

    private static List<Field> instanceFields(Class<?> c) {
        List<Field> out = new ArrayList<>();
        for (Field f : c.getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isStatic(m) || Modifier.isTransient(m) || f.isSynthetic()) {
                continue;
            }
            f.setAccessible(true);
            out.add(f);
        }
        return out;
    }

    private static void fill(Object o, Object fresh, int[] k) throws Exception {
        Class<?> c = o.getClass();
        for (Field f : instanceFields(c)) {
            Class<?> t = f.getType();
            Object def = f.get(fresh);
            if (t.isArray()) {
                Object arr = f.get(o);
                int n = Array.getLength(arr);
                for (int i = 0; i < n; i++) {
                    Array.set(arr, i, value(t.getComponentType(), Array.get(Array.newInstance(t.getComponentType(), 1), 0), k));
                }
            } else if (t.isPrimitive() || t.isEnum()) {
                if (Modifier.isFinal(f.getModifiers())) {
                    continue;
                }
                if (t == int.class && COUNT_FIELDS.contains(f.getName())) {
                    f.setInt(o, maxOf(c));
                } else {
                    f.set(o, value(t, def, k));
                }
            } else if (t == String.class) {
                continue;
            } else {
                fill(f.get(o), f.get(fresh), k);
            }
        }
    }

    private static Object value(Class<?> t, Object def, int[] k) {
        int n = k[0]++;
        if (t == double.class) {
            return n + 0.5;
        }
        if (t == float.class) {
            return n + 0.5f;
        }
        if (t == long.class) {
            return 1_000_000_007L * n;
        }
        if (t == int.class) {
            return n + 3;
        }
        if (t == short.class) {
            return (short) (n + 3);
        }
        if (t == byte.class) {
            return (byte) (n % 100 + 1);
        }
        if (t == boolean.class) {
            return def == null ? Boolean.TRUE : !((Boolean) def);
        }
        if (t.isEnum()) {
            Object[] v = t.getEnumConstants();
            Object pick = v[v.length - 1];
            return pick.equals(def) && v.length > 1 ? v[0] : pick;
        }
        throw new AssertionError("no test value for " + t);
    }

    private static int maxOf(Class<?> c) throws Exception {
        for (Field f : c.getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isStatic(m) && f.getType() == int.class
                    && (f.getName().startsWith("MAX_") || f.getName().equals("CAPACITY"))) {
                f.setAccessible(true);
                return f.getInt(null);
            }
        }
        throw new AssertionError(c.getSimpleName() + " has a count field but no MAX_ or CAPACITY constant");
    }

    private static String diff(Object a, Object b, String path) throws Exception {
        for (Field f : instanceFields(a.getClass())) {
            Object x = f.get(a);
            Object y = f.get(b);
            String p = path + "." + f.getName();
            Class<?> t = f.getType();
            if (t.isArray()) {
                int n = Array.getLength(x);
                if (n != Array.getLength(y)) {
                    return p + " length";
                }
                for (int i = 0; i < n; i++) {
                    if (!same(Array.get(x, i), Array.get(y, i))) {
                        return p + "[" + i + "] was " + Array.get(x, i) + ", read " + Array.get(y, i);
                    }
                }
            } else if (t.isPrimitive() || t.isEnum() || t == String.class) {
                if (!same(x, y)) {
                    return p + " was " + x + ", read " + y;
                }
            } else {
                String d = diff(x, y, p);
                if (d != null) {
                    return d;
                }
            }
        }
        return null;
    }

    private static boolean same(Object x, Object y) {
        if (x instanceof Double && y instanceof Double) {
            return Double.doubleToRawLongBits((Double) x) == Double.doubleToRawLongBits((Double) y);
        }
        return x == null ? y == null : x.equals(y);
    }
}
