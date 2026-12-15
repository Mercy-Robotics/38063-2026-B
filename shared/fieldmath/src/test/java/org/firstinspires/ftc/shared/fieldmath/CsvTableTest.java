package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.lang.reflect.Method;
import java.util.Map;

import org.junit.Test;

/** The card file format: the hub writer (preallocated, allocation-free while timing) and the laptop reader. */
public class CsvTableTest {
    @Test
    public void writeThenReadRoundTrip() {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL01, 10);
        Map<String, String> h = CsvTable.header("card", "FL-01", "method", "FL-01/1", "fieldlab", "0000000", "sdk",
                "12.0", "hub", "synthetic", "run", "1", "start", "2027-01-03T10:00:00", "mode", "cost");
        w.row();
        w.set(0, "cost").set(1, "bulkCH").set(2, 0).set(3, 2000000L).set(4, "");
        w.row();
        w.set(0, "cost").set(1, "bulkCH").set(2, 1).set(3, 2100000L).set(4, "a, b\nc");
        String text = w.toText(h);
        assertEquals("# card=FL-01\n# method=FL-01/1\n# fieldlab=0000000\n# sdk=12.0\n# hub=synthetic\n# run=1\n"
                + "# start=2027-01-03T10:00:00\n# mode=cost\n"
                + "section,kind,i,ns,note\n"
                + "cost,bulkCH,0,2000000,\n"
                + "cost,bulkCH,1,2100000,a; b c\n", text);

        CsvTable t = CsvTable.parse(text);
        assertEquals("FL-01", t.header("card"));
        assertEquals(8, t.header().size());
        assertTrue(CardFormat.columnsMatch(CardFormat.FL01, t));
        assertTrue(CardFormat.missingHeader(CardFormat.FL01, t.header()).isEmpty());
        assertEquals(2, t.rowCount());
        assertEquals(2100000L, t.longAt(1, "ns"));
        assertEquals("bulkCH", t.cell(0, "kind"));
        assertEquals("a; b c", t.cell(1, 4));
        assertEquals("", t.cell(0, "note"));
    }

    @Test
    public void doublesAndEmptyCells() {
        CsvTable.Writer w = new CsvTable.Writer(new String[]{"a", "b", "c"}, new char[]{'d', 'l', 's'}, 4);
        w.row();
        w.set(0, 1.5).set(1, 2.9).set(2, (String) null);
        w.row(); // nothing set: NaN, 0, empty
        CsvTable t = CsvTable.parse(w.toText(null));
        assertEquals(1.5, t.doubleAt(0, "a"), 0);
        assertEquals("a long column takes a double rounded toward zero", 2, t.longAt(0, "b"));
        assertTrue(Double.isNaN(t.doubleAt(1, "a")));
        assertEquals(0, t.longAt(1, 1));
        assertEquals("", t.cell(1, "c"));
        assertFalse(t.hasColumn("zz"));
    }

    @Test
    public void aFullBufferDropsAndCounts() {
        CsvTable.Writer w = new CsvTable.Writer(new String[]{"x"}, new char[]{'l'}, 2);
        assertEquals(0, w.row());
        assertEquals(1, w.row());
        assertEquals(-1, w.row());
        w.set(0, 99L); // ignored
        assertEquals(1, w.dropped());
        assertEquals(2, w.size());
        w.clear();
        assertEquals(0, w.size());
        assertEquals(0, w.dropped());
        assertEquals(2, w.capacity());
    }

    @Test
    public void readerToleratesNoHeaderCrLfAndBlankLines() {
        CsvTable t = CsvTable.parse("pose,hive,hiveState,dxMm,dyMm,headingDeg\r\n\r\n1,red,audUp,100,-200,90\r\n");
        assertTrue(CardFormat.columnsMatch(CardFormat.FL10_POSES_FILE, t));
        assertTrue(t.header().isEmpty());
        assertEquals(-200, t.doubleAt(0, "dyMm"), 0);
        CsvTable c = CsvTable.parse("# a comment line\n# k=v\nx\n1\n");
        assertEquals("v", c.header("k"));
        assertEquals(1, c.header().size());
    }

    @Test
    public void readerErrorsNameTheLine() {
        String[] bad = {"", "# k=v\n", "a,b\n1\n", "# k=1\n# k=2\na\n"};
        for (String s : bad) {
            try {
                CsvTable.parse(s);
                fail("should refuse: " + s);
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage().startsWith("csv"));
            }
        }
        try {
            CsvTable.parse("a\n1\n").column("b");
            fail();
        } catch (IllegalArgumentException expected) {
            // ok
        }
    }

    @Test
    public void writerRejectsWrongTypes() {
        CsvTable.Writer w = new CsvTable.Writer(new String[]{"t", "n"}, new char[]{'s', 'l'}, 1);
        w.row();
        try {
            w.set(0, 1L);
            fail();
        } catch (IllegalArgumentException expected) {
            // ok
        }
        try {
            w.set(1, "x");
            fail();
        } catch (IllegalArgumentException expected) {
            // ok
        }
        try {
            new CsvTable.Writer(new String[]{"a"}, new char[]{'q'}, 1);
            fail();
        } catch (IllegalArgumentException expected) {
            // ok
        }
    }

    @Test
    public void timedCallsAllocateNothing() throws Exception {
        Object bean;
        Method bytes;
        try {
            bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean").invoke(null);
            Class<?> sun = Class.forName("com.sun.management.ThreadMXBean");
            bytes = sun.getMethod("getThreadAllocatedBytes", long.class);
        } catch (ReflectiveOperationException e) {
            return; // no counter on this JVM
        }
        long id = Thread.currentThread().getId();
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL02, 50_000);
        String mix = "QUIET";
        String variant = "laptop";
        long overhead = Long.MAX_VALUE;
        for (int i = 0; i < 100; i++) {
            long a = (Long) bytes.invoke(bean, id);
            long b = (Long) bytes.invoke(bean, id);
            overhead = Math.min(overhead, b - a);
        }
        long best = Long.MAX_VALUE;
        for (int pass = 0; pass < 5 && best > 0; pass++) {
            w.clear();
            long a = (Long) bytes.invoke(bean, id);
            for (int i = 0; i < 10_000; i++) {
                w.row();
                w.set(0, mix).set(1, variant).set(2, (long) i).set(3, 1000L * i).set(4, 10_000_000L).set(5, 0L)
                        .set(6, 0L).set(7, 0L).set(8, 0L);
            }
            long b = (Long) bytes.invoke(bean, id);
            best = Math.min(best, Math.max(0, b - a - overhead));
        }
        assertEquals("CsvTable.Writer row/set allocate", 0, best);
        assertArrayEquals(CardFormat.FL02_COLUMNS, CsvTable.parse(w.toText(null)).columns());
    }
}
