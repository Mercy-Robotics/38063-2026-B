package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.junit.Test;

/** The JSON model: byte-for-byte round trips, the deterministic writer, the parser's errors, and G17's precision rules. */
public class FieldLabJsonTest {
    private static final String CANONICAL = "{\n"
            + "  \"schema\": 1,\n"
            + "  \"note\": \"a \\\"quoted\\\" note\\nwith a line break and \\\\ and \\u0001\",\n"
            + "  \"values\": {\n"
            + "    \"empty\": {},\n"
            + "    \"list\": [],\n"
            + "    \"nums\": [1, 2.50, -0.001, 123456789],\n"
            + "    \"objs\": [\n"
            + "      {\n"
            + "        \"a\": true,\n"
            + "        \"b\": null\n"
            + "      },\n"
            + "      [1, \"x\"]\n"
            + "    ],\n"
            + "    \"z\": false,\n"
            + "    \"a\": \"insertion order, not sorted\"\n"
            + "  }\n"
            + "}";

    @Test
    public void canonicalTextRoundTripsByteForByte() {
        Object v = FieldLabJson.parse(CANONICAL);
        assertEquals(CANONICAL, FieldLabJson.write(v));
        assertEquals(CANONICAL, FieldLabJson.write(FieldLabJson.parse(FieldLabJson.write(v))));
    }

    @Test
    public void theFullFixtureRoundTripsByteForByte() throws Exception {
        String text = FullFixture.resource();
        assertEquals(text, FieldLabJson.write(FieldLabJson.parse(text)) + "\n");
    }

    @Test
    public void parseKeepsNumbersExactlyAndOrder() {
        @SuppressWarnings("unchecked")
        Map<String, Object> m = (Map<String, Object>) FieldLabJson.parse(" {\"b\": 2.00, \"a\": [1e3, -0.5]} ");
        assertEquals(Arrays.asList("b", "a"), new ArrayList<String>(m.keySet()));
        assertEquals("2.00", ((BigDecimal) m.get("b")).toPlainString());
        List<?> a = (List<?>) m.get("a");
        assertEquals(0, new BigDecimal("1000").compareTo((BigDecimal) a.get(0)));
        assertEquals("{\n  \"b\": 2.00,\n  \"a\": [1000, -0.5]\n}", FieldLabJson.write(m));
    }

    @Test
    public void writerIsDeterministicForBuiltValues() {
        Map<String, Object> m = new LinkedHashMap<String, Object>();
        m.put("ms", FieldLabJson.ms(2.004));
        m.put("count", 3);
        m.put("text", "\u00e9 and tab\t");
        m.put("flag", Boolean.TRUE);
        m.put("none", null);
        String a = FieldLabJson.write(m);
        String b = FieldLabJson.write(m);
        assertEquals(a, b);
        assertEquals("{\n  \"ms\": 2,\n  \"count\": 3,\n  \"text\": \"\u00e9 and tab\\t\",\n  \"flag\": true,\n"
                + "  \"none\": null\n}", a);
        assertTrue(!a.contains("\r"));
    }

    @Test
    public void baseIndentShiftsNestedLines() {
        Map<String, Object> m = new LinkedHashMap<String, Object>();
        m.put("k", Arrays.<Object>asList(BigDecimal.ONE));
        assertEquals("{\n      \"k\": [1]\n    }", FieldLabJson.write(m, 4));
    }

    @Test
    public void aDoubleMustBeRoundedFirst() {
        try {
            FieldLabJson.write(Arrays.<Object>asList(1.5));
            fail("a raw double must be refused");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("round"));
        }
    }

    @Test
    public void precisionRulesOfG17() {
        assertEquals("2", FieldLabJson.ms(2.0).toPlainString());
        assertEquals("2", FieldLabJson.ms(2.004).toPlainString());
        assertEquals("2", FieldLabJson.ms(2.005).toPlainString()); // the double nearest 2.005 is just below it
        assertEquals(BigDecimal.valueOf(201, 2).toPlainString(), FieldLabJson.ms(2.0051).toPlainString());
        assertEquals("0.0123", FieldLabJson.ms(0.012345).toPlainString());
        assertEquals("1230", FieldLabJson.ms(1234.5).toPlainString());
        assertEquals("200000000", FieldLabJson.ratio(2e8).toPlainString());
        assertEquals("-0.333", FieldLabJson.ratio(-1.0 / 3).toPlainString());
        assertEquals("0", FieldLabJson.ms(0).toPlainString());
        assertEquals("400", FieldLabJson.mm(400.4).toPlainString());
        assertEquals("-12", FieldLabJson.mm(-12.3).toPlainString());
        assertEquals("0", FieldLabJson.mm(-0.2).toPlainString());
        assertEquals("0.1", FieldLabJson.exact(0.1).toPlainString());
        assertEquals("1", FieldLabJson.exact(1.0).toPlainString());
        assertEquals("7", FieldLabJson.count(7).toPlainString());
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY}) {
            try {
                FieldLabJson.ms(bad);
                fail("non-finite must throw");
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
    }

    @Test
    public void parserErrorsNameTheLine() {
        String[] bad = {"", "{", "{\"a\" 1}", "{\"a\": 1,}", "[1 2]", "{\"a\": 1, \"a\": 2}", "01", "1.", "-", "tru",
                "\"open", "{\"a\": 1} x", "\"bad \\q escape\"", "{1: 2}"};
        for (String s : bad) {
            try {
                FieldLabJson.parse(s);
                fail("should not parse: " + s);
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().startsWith("JSON: "));
            }
        }
        try {
            FieldLabJson.parse("{\n  \"a\": 1,\n  \"b\": ?\n}");
            fail();
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("line 3"));
        }
    }

    @Test
    public void literalsAndEscapes() {
        assertEquals(Boolean.TRUE, FieldLabJson.parse("true"));
        assertNull(FieldLabJson.parse("null"));
        assertEquals("a/b\u00e9", FieldLabJson.parse("\"a\\/b\\u00e9\""));
    }
}
