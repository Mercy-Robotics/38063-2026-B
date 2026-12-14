package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

import org.firstinspires.ftc.teamcode.io.TuningInputs;
import org.junit.Test;

/**
 * M1-PLAN.md 3.6 (G15): the tuning shadow diffs only when the counter moved, logs each change as (slot, bits), and
 * {@code apply} puts logged changes back so replay sees the same values. QbTuning: one shadowed field per public static
 * non-final field, none unsupported. Every QbTuning value this test changes is restored.
 */
public class TuningShadowTest {
    /** A private root so the counter and diff logic are tested without touching QbTuning. */
    public static final class Root {
        public static final class A {
            public static double GAIN = 1.5;
            public static int COUNT = 3;
            public static final double FIXED = 9.0;
        }

        public static final class B {
            public static boolean ON = false;
            public static double[] ROW = {1.0, 2.0};
            public static double[][] GRID = {{1.0, 2.0}, {3.0, 4.0}};
            public static long BIG = 7L;
        }
    }

    @Test
    public void slotsAreOnePerScalarAndOnePerElementInNameOrder() {
        TuningShadow t = new TuningShadow(Root.class);
        assertEquals(6, t.fieldCount());
        assertEquals(0, t.unsupported());
        assertEquals(2 + 1 + 2 + 4 + 1, t.slotCount());
        assertEquals("A.COUNT", t.fieldName(0));
        assertEquals("A.GAIN", t.fieldName(1));
        assertEquals(t.slotOf("B.GRID", 0) + 3, t.slotOf("B.GRID", 3));
        assertEquals(-1, t.slotOf("B.ROW", 2));
        assertEquals(-1, t.slotOf("A.FIXED", 0));
    }

    @Test
    public void bumpsFromTwoThreadsAreAllCounted() throws InterruptedException {
        // Review finding 2: Kinetic's listener can run on two threads; a volatile ++ could lose a bump.
        final int each = 50_000;
        int before = TuningShadow.changeCount();
        Runnable r = () -> {
            for (int i = 0; i < each; i++) {
                TuningShadow.bump();
            }
        };
        Thread a = new Thread(r);
        Thread b = new Thread(r);
        a.start();
        b.start();
        a.join();
        b.join();
        assertEquals(2 * each, TuningShadow.changeCount() - before);
    }

    @Test
    public void anEditAfterTheDiffIsReadNextLoopNotThisOne() {
        // Review R3: loop logic reads the view, so an edit landing after step 3 is used and logged on the same loop.
        TuningShadow t = new TuningShadow(Root.class);
        TuningInputs in = new TuningInputs();
        int slot = t.slotOf("A.GAIN", 0);
        double old = Root.A.GAIN;
        try {
            t.diff(in);                                  // step 3 of loop N
            Root.A.GAIN = 4.0;                           // Kinetic's thread, during loop N's logic
            TuningShadow.bump();
            assertEquals("loop N still reads the step-3 value", old, t.getDouble(slot), 0.0);
            t.diff(in);                                  // step 3 of loop N+1
            assertEquals(1, in.count);
            assertEquals("logged on the loop that first uses it", 4.0, t.getDouble(slot), 0.0);
        } finally {
            Root.A.GAIN = old;
        }
    }

    @Test
    public void diffRunsOnlyWhenTheCounterMoved() {
        TuningShadow t = new TuningShadow(Root.class);
        TuningInputs in = new TuningInputs();
        double old = Root.A.GAIN;
        double oldCell = Root.B.GRID[1][0];
        try {
            Root.A.GAIN = 2.25;
            Root.B.GRID[1][0] = -3.0;
            t.diff(in);
            assertEquals("no bump, no scan", 0, in.count);
            TuningShadow.bump();
            t.diff(in);
            assertEquals(2, in.count);
            assertEquals(t.slotOf("A.GAIN", 0), in.slot[0]);
            assertEquals(2.25, Double.longBitsToDouble(in.bits[0]), 0.0);
            assertEquals(t.slotOf("B.GRID", 2), in.slot[1]);
            assertEquals(-3.0, Double.longBitsToDouble(in.bits[1]), 0.0);
            t.diff(in);
            assertEquals("a value is logged once", 0, in.count);
        } finally {
            Root.A.GAIN = old;
            Root.B.GRID[1][0] = oldCell;
        }
    }

    @Test
    public void moreChangesThanOneLoopHoldsWaitWithPending() {
        TuningShadow t = new TuningShadow(QbTuning.class);
        TuningInputs in = new TuningInputs();
        Field[] doubles = scalarDoubles();
        double[] saved = new double[doubles.length];
        try {
            int changed = 0;
            for (int i = 0; i < doubles.length && changed < TuningInputs.CAPACITY + 5; i++, changed++) {
                saved[i] = doubles[i].getDouble(null);
                doubles[i].setDouble(null, saved[i] + 1.0);
            }
            TuningShadow.bump();
            t.diff(in);
            assertEquals(TuningInputs.CAPACITY, in.count);
            assertTrue(in.pending);
            t.diff(in);
            assertEquals(5, in.count);
            assertFalse(in.pending);
            t.diff(in);
            assertEquals(0, in.count);
        } catch (IllegalAccessException e) {
            throw new AssertionError(e);
        } finally {
            for (int i = 0; i < Math.min(doubles.length, TuningInputs.CAPACITY + 5); i++) {
                try {
                    doubles[i].setDouble(null, saved[i]);
                } catch (IllegalAccessException e) {
                    throw new AssertionError(e);
                }
            }
        }
    }

    @Test
    public void applyReplaysLoggedChanges() {
        TuningShadow live = new TuningShadow(Root.class);
        TuningShadow replay = new TuningShadow(Root.class);
        TuningInputs in = new TuningInputs();
        double oldGain = Root.A.GAIN;
        boolean oldOn = Root.B.ON;
        int oldCount = Root.A.COUNT;
        try {
            Root.A.GAIN = 4.0;
            Root.B.ON = true;
            Root.A.COUNT = 11;
            TuningShadow.bump();
            live.diff(in);
            assertEquals(3, in.count);
            Root.A.GAIN = oldGain;
            Root.B.ON = oldOn;
            Root.A.COUNT = oldCount;
            replay.apply(in);
            assertEquals(4.0, Root.A.GAIN, 0.0);
            assertTrue(Root.B.ON);
            assertEquals(11, Root.A.COUNT);
            TuningShadow.bump();
            TuningInputs again = new TuningInputs();
            replay.diff(again);
            assertEquals("applied values are already in the shadow", 0, again.count);
        } finally {
            Root.A.GAIN = oldGain;
            Root.B.ON = oldOn;
            Root.A.COUNT = oldCount;
        }
    }

    @Test
    public void qbTuningHasOneShadowedFieldPerTunableAndNoneUnsupported() {
        TuningShadow t = new TuningShadow();
        int expected = 0;
        for (Class<?> nested : QbTuning.class.getDeclaredClasses()) {
            for (Field f : nested.getDeclaredFields()) {
                int m = f.getModifiers();
                if (Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m) && !f.isSynthetic()) {
                    expected++;
                }
            }
        }
        assertEquals(expected, t.fieldCount());
        assertEquals(0, t.unsupported());
        assertTrue(t.slotCount() >= t.fieldCount());
        for (int s = 0; s < t.slotCount(); s++) {
            assertTrue(t.fieldOfSlot(s) >= 0 && t.fieldOfSlot(s) < t.fieldCount());
        }
        TuningInputs in = new TuningInputs();
        t.forceScan();
        t.diff(in);
        assertEquals("a fresh shadow sees no change", 0, in.count);
    }

    private static Field[] scalarDoubles() {
        java.util.List<Field> out = new java.util.ArrayList<>();
        Class<?>[] nested = QbTuning.class.getDeclaredClasses();
        java.util.Arrays.sort(nested, (a, b) -> a.getSimpleName().compareTo(b.getSimpleName()));
        for (Class<?> c : nested) {
            for (Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m) && f.getType() == double.class) {
                    out.add(f);
                }
            }
        }
        return out.toArray(new Field[0]);
    }
}
