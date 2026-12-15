package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.math.BigDecimal;
import java.util.LinkedHashMap;
import java.util.Map;

import org.junit.Test;

/**
 * The section writer (M2-PLAN.md 3.1): only the section's bytes change, {@code values} stays an object, a new section is
 * inserted after the others, and the per-key changes against the old section are listed (the FL-01 two-day check).
 */
public class FieldLabWriterTest {
    private static final String ONE_LINE = "{\"schema\": 1, \"note\": \"n\", \"values\": {}}\n";

    @Test
    public void insertsIntoTheRealEmptyFileKeepingEveryOtherByte() throws Exception {
        String real = FieldLabData.readAll(new java.io.FileInputStream(FieldLabData.find()));
        FieldLabWriter.Result r = FieldLabWriter.replace(real, FieldLabKeys.CPU_FACTOR, cpu("5"));
        assertTrue(r.added);
        assertTrue(r.changes.isEmpty());
        int open = real.indexOf("\"values\": {}") + "\"values\": ".length();
        assertEquals("bytes before values' brace", real.substring(0, open), r.text.substring(0, open));
        assertTrue("bytes after values' closing brace", r.text.endsWith(real.substring(open + 2)));
        FieldLabData d = FieldLabData.parse(r.text);
        assertEquals(5, d.section(FieldLabKeys.CPU_FACTOR).child("hubNsPerCall").number("K1"), 0);
        assertEquals(FieldLabData.parse(real).note(), d.note());
    }

    @Test
    public void exactTextForANewSectionInAOneLineFile() {
        FieldLabWriter.Result r = FieldLabWriter.replace(ONE_LINE, "cpuFactor", cpu("5"));
        assertEquals("{\"schema\": 1, \"note\": \"n\", \"values\": {\n"
                + "  \"cpuFactor\": {\n"
                + "    \"hubNsPerCall\": {\n"
                + "      \"K1\": 5\n"
                + "    }\n"
                + "  }\n"
                + "}}\n", r.text);
    }

    @Test
    public void replacingKeepsOtherSectionsByteForByteAndListsChanges() {
        String a = FieldLabWriter.replace(ONE_LINE, "cpuFactor", cpu("5")).text;
        String b = FieldLabWriter.replace(a, "sdStall", single("longestMs", "50")).text;
        assertTrue(b.contains("\"cpuFactor\""));
        int cpuEnd = b.indexOf("\"sdStall\"");
        assertEquals("the first section is untouched", a.substring(0, a.lastIndexOf("\n}}")), b.substring(0,
                b.lastIndexOf(",\n", cpuEnd)));

        FieldLabWriter.Result r = FieldLabWriter.replace(b, "cpuFactor", cpu("6"));
        assertFalse(r.added);
        assertEquals(1, r.changes.size());
        FieldLabWriter.Change c = r.changes.get(0);
        assertEquals("cpuFactor.hubNsPerCall.K1", c.path);
        assertEquals(20, c.pct, 1e-9);
        assertEquals("cpuFactor.hubNsPerCall.K1: 5 -> 6 (+20%)", c.toString());
        String sdBefore = b.substring(b.indexOf("\"sdStall\""));
        assertTrue("the other section keeps its bytes", r.text.endsWith(sdBefore));
        assertEquals("cpuFactor.hubNsPerCall.K1: 5 -> 6 (+20%)\n", r.report());

        FieldLabWriter.Result same = FieldLabWriter.replace(r.text, "cpuFactor", cpu("6"));
        assertEquals("writing the same section again changes nothing", r.text, same.text);
        assertTrue(same.changes.isEmpty());
    }

    @Test
    public void addedRemovedAndListChanges() {
        Map<String, Object> o = new LinkedHashMap<String, Object>();
        o.put("a", new BigDecimal("1"));
        o.put("gone", "x");
        o.put("row", FieldLabJson.parse("[400, 900]"));
        o.put("bins", FieldLabJson.parse("[1, 2, 3]"));
        Map<String, Object> n = new LinkedHashMap<String, Object>();
        n.put("a", new BigDecimal("1"));
        n.put("row", FieldLabJson.parse("[400, 910]"));
        n.put("bins", FieldLabJson.parse("[1, 2, 4]"));
        n.put("new", Boolean.TRUE);
        java.util.List<FieldLabWriter.Change> ch = FieldLabWriter.changes("s", o, n);
        assertEquals(4, ch.size());
        assertEquals("s.gone: removed", ch.get(0).toString());
        assertEquals("s.row[1]: 900 -> 910 (+1.11%)", ch.get(1).toString());
        assertEquals("s.bins: [3 items] -> [3 items]", ch.get(2).toString());
        assertEquals("s.new: added", ch.get(3).toString());
    }

    @Test
    public void indentedFilesKeepTheirIndent() {
        String pretty = "{\n  \"schema\": 1,\n  \"values\": {\n    \"x\": {\n      \"k\": 1\n    }\n  }\n}\n";
        String out = FieldLabWriter.replace(pretty, "x", single("k", "2")).text;
        assertEquals("{\n  \"schema\": 1,\n  \"values\": {\n    \"x\": {\n      \"k\": 2\n    }\n  }\n}\n", out);
        String added = FieldLabWriter.replace(pretty, "y", single("k", "3")).text;
        assertEquals("{\n  \"schema\": 1,\n  \"values\": {\n    \"x\": {\n      \"k\": 1\n    },\n"
                + "    \"y\": {\n      \"k\": 3\n    }\n  }\n}\n", added);
        assertNotNull(FieldLabData.parse(added).section("y"));
    }

    @Test
    public void refusesFilesWithoutAnObjectValues() {
        String[] bad = {"[]", "{\"schema\": 1}", "{\"schema\": 1, \"values\": []}"};
        for (String s : bad) {
            try {
                FieldLabWriter.replace(s, "cpuFactor", cpu("1"));
                fail("should refuse " + s);
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
    }

    @Test
    public void theRealFileIsUnchangedOnDisk() throws Exception {
        File f = FieldLabData.find();
        String before = FieldLabData.readAll(new java.io.FileInputStream(f));
        FieldLabWriter.replace(before, FieldLabKeys.CPU_FACTOR, cpu("5"));
        assertEquals("the writer returns text and never writes the file", before,
                FieldLabData.readAll(new java.io.FileInputStream(f)));
    }

    private static Map<String, Object> cpu(String k1) {
        Map<String, Object> ns = new LinkedHashMap<String, Object>();
        ns.put("K1", new BigDecimal(k1));
        Map<String, Object> s = new LinkedHashMap<String, Object>();
        s.put("hubNsPerCall", ns);
        return s;
    }

    private static Map<String, Object> single(String k, String v) {
        Map<String, Object> s = new LinkedHashMap<String, Object>();
        s.put(k, new BigDecimal(v));
        return s;
    }
}
