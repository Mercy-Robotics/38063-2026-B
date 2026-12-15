package org.firstinspires.ftc.shared.fieldmath;

import java.math.BigDecimal;
import java.math.MathContext;
import java.math.RoundingMode;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * A minimal JSON model for {@code data/fieldlab.json} and the FieldLab reports (M2-PLAN.md 3.1, G17). Values are plain
 * Java objects: an object is a {@code LinkedHashMap<String, Object>} (insertion order kept), an array a
 * {@code List<Object>}, a number a {@link BigDecimal} (exactly as written), a string, a {@code Boolean}, or {@code null}.
 * <p>
 * The writer is deterministic: 2-space indent, keys in insertion order, {@code \n} line ends, no trailing newline (the
 * caller adds the file's own). An array whose items are all scalars is written on one line ({@code [1, 2, 3]}); an empty
 * object or array is {@code {}} or {@code []}. Numbers are written with {@link BigDecimal#toPlainString()}, so a text the
 * writer made parses and writes back byte for byte. A {@code double} is never written directly: round it first with
 * {@link #ms}, {@link #ratio}, {@link #mm}, or {@link #exact}, so every stored number has a stated precision (G17).
 */
public final class FieldLabJson {
    private static final MathContext THREE = new MathContext(3, RoundingMode.HALF_EVEN);

    private FieldLabJson() {
    }

    // ------------------------------------------------------------------------------------------------------ rounding

    /** Milliseconds at 3 significant digits (G17): 2.004 to 2, 0.012345 to 0.0123, 1234.5 to 1230. */
    public static BigDecimal ms(double x) {
        return sig3(x);
    }

    /** A ratio, rate, or other unitless value at 3 significant digits (G17). */
    public static BigDecimal ratio(double x) {
        return sig3(x);
    }

    /** Millimeters to a whole mm (G17: tag poses are tape-checked to about 2 mm). */
    public static BigDecimal mm(double x) {
        requireFinite(x);
        BigDecimal b = new BigDecimal(x).setScale(0, RoundingMode.HALF_EVEN);
        return b.signum() == 0 ? BigDecimal.ZERO : b;
    }

    /** A double written as its shortest decimal form (for exact settings such as a bin width), trailing zeros dropped. */
    public static BigDecimal exact(double x) {
        requireFinite(x);
        return plain(BigDecimal.valueOf(x));
    }

    /** A count. */
    public static BigDecimal count(long n) {
        return BigDecimal.valueOf(n);
    }

    private static BigDecimal sig3(double x) {
        requireFinite(x);
        if (x == 0) {
            return BigDecimal.ZERO;
        }
        return plain(new BigDecimal(x).round(THREE));
    }

    private static BigDecimal plain(BigDecimal b) {
        if (b.signum() == 0) {
            return BigDecimal.ZERO;
        }
        b = b.stripTrailingZeros();
        return b.scale() < 0 ? b.setScale(0) : b;
    }

    private static void requireFinite(double x) {
        if (Double.isNaN(x) || Double.isInfinite(x)) {
            throw new IllegalArgumentException("not a finite number: " + x);
        }
    }

    // -------------------------------------------------------------------------------------------------------- writer

    /** The value as deterministic JSON text at indent level 0. */
    public static String write(Object v) {
        return write(v, 0);
    }

    /** The value as JSON text whose nested lines start {@code baseIndent} spaces in (the first line is not indented). */
    public static String write(Object v, int baseIndent) {
        StringBuilder b = new StringBuilder();
        writeValue(b, v, baseIndent);
        return b.toString();
    }

    private static void writeValue(StringBuilder b, Object v, int indent) {
        if (v instanceof Map) {
            Map<?, ?> m = (Map<?, ?>) v;
            if (m.isEmpty()) {
                b.append("{}");
                return;
            }
            b.append("{\n");
            boolean first = true;
            for (Map.Entry<?, ?> e : m.entrySet()) {
                if (!(e.getKey() instanceof String)) {
                    throw new IllegalArgumentException("object keys must be strings: " + e.getKey());
                }
                if (!first) {
                    b.append(",\n");
                }
                first = false;
                spaces(b, indent + 2);
                writeString(b, (String) e.getKey());
                b.append(": ");
                writeValue(b, e.getValue(), indent + 2);
            }
            b.append('\n');
            spaces(b, indent);
            b.append('}');
        } else if (v instanceof List) {
            List<?> l = (List<?>) v;
            if (l.isEmpty()) {
                b.append("[]");
                return;
            }
            boolean scalars = true;
            for (Object o : l) {
                scalars &= !(o instanceof Map) && !(o instanceof List);
            }
            if (scalars) {
                b.append('[');
                for (int i = 0; i < l.size(); i++) {
                    if (i > 0) {
                        b.append(", ");
                    }
                    writeValue(b, l.get(i), indent);
                }
                b.append(']');
                return;
            }
            b.append("[\n");
            for (int i = 0; i < l.size(); i++) {
                if (i > 0) {
                    b.append(",\n");
                }
                spaces(b, indent + 2);
                writeValue(b, l.get(i), indent + 2);
            }
            b.append('\n');
            spaces(b, indent);
            b.append(']');
        } else if (v instanceof String) {
            writeString(b, (String) v);
        } else if (v instanceof BigDecimal) {
            b.append(((BigDecimal) v).toPlainString());
        } else if (v instanceof Integer || v instanceof Long || v instanceof Short || v instanceof Byte) {
            b.append(((Number) v).longValue());
        } else if (v instanceof Boolean) {
            b.append(((Boolean) v).booleanValue() ? "true" : "false");
        } else if (v == null) {
            b.append("null");
        } else {
            throw new IllegalArgumentException("cannot write " + v.getClass().getSimpleName()
                    + " (round a double with ms, ratio, mm, or exact first)");
        }
    }

    private static void spaces(StringBuilder b, int n) {
        for (int i = 0; i < n; i++) {
            b.append(' ');
        }
    }

    static void writeString(StringBuilder b, String s) {
        b.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"':
                    b.append("\\\"");
                    break;
                case '\\':
                    b.append("\\\\");
                    break;
                case '\n':
                    b.append("\\n");
                    break;
                case '\r':
                    b.append("\\r");
                    break;
                case '\t':
                    b.append("\\t");
                    break;
                case '\b':
                    b.append("\\b");
                    break;
                case '\f':
                    b.append("\\f");
                    break;
                default:
                    if (c < 0x20) {
                        String h = Integer.toHexString(c);
                        b.append("\\u");
                        for (int k = h.length(); k < 4; k++) {
                            b.append('0');
                        }
                        b.append(h);
                    } else {
                        b.append(c);
                    }
            }
        }
        b.append('"');
    }

    // -------------------------------------------------------------------------------------------------------- parser

    /** Parses one JSON value (the whole text, surrounding white space allowed). Throws IllegalArgumentException. */
    public static Object parse(String text) {
        Parser p = new Parser(text);
        p.ws();
        Object v = p.value();
        p.ws();
        if (p.pos != text.length()) {
            throw p.error("unexpected text after the value");
        }
        return v;
    }

    /** One member of a scanned object: where its key starts and where its value starts and ends (end exclusive). */
    static final class Member {
        final String key;
        final int keyStart;
        final int valueStart;
        final int valueEnd;

        Member(String key, int keyStart, int valueStart, int valueEnd) {
            this.key = key;
            this.keyStart = keyStart;
            this.valueStart = valueStart;
            this.valueEnd = valueEnd;
        }
    }

    /** The members of the object starting at {@code objStart} and the index of its closing brace. */
    static final class ObjectScan {
        final List<Member> members = new ArrayList<Member>();
        int close;

        Member get(String key) {
            for (Member m : members) {
                if (m.key.equals(key)) {
                    return m;
                }
            }
            return null;
        }
    }

    /** Scans the object whose '{' is at {@code objStart} (FieldLabWriter's byte-keeping edit). */
    static ObjectScan scanObject(String text, int objStart) {
        Parser p = new Parser(text);
        p.pos = objStart;
        ObjectScan s = new ObjectScan();
        p.expect('{');
        p.ws();
        if (p.peek() == '}') {
            s.close = p.pos;
            return s;
        }
        while (true) {
            p.ws();
            int keyStart = p.pos;
            String key = p.string();
            p.ws();
            p.expect(':');
            p.ws();
            int vs = p.pos;
            p.value();
            s.members.add(new Member(key, keyStart, vs, p.pos));
            p.ws();
            char c = p.next();
            if (c == '}') {
                s.close = p.pos - 1;
                return s;
            }
            if (c != ',') {
                throw p.error("expected ',' or '}'");
            }
        }
    }

    /** Index of the first non-white-space character at or after {@code i}. */
    static int skipWs(String text, int i) {
        while (i < text.length() && isWs(text.charAt(i))) {
            i++;
        }
        return i;
    }

    private static boolean isWs(char c) {
        return c == ' ' || c == '\n' || c == '\r' || c == '\t';
    }

    private static final class Parser {
        final String s;
        int pos;

        Parser(String s) {
            this.s = s;
        }

        IllegalArgumentException error(String what) {
            int line = 1;
            int col = 1;
            for (int i = 0; i < pos && i < s.length(); i++) {
                if (s.charAt(i) == '\n') {
                    line++;
                    col = 1;
                } else {
                    col++;
                }
            }
            return new IllegalArgumentException("JSON: " + what + " at line " + line + ", column " + col);
        }

        void ws() {
            pos = skipWs(s, pos);
        }

        char peek() {
            if (pos >= s.length()) {
                throw error("unexpected end of text");
            }
            return s.charAt(pos);
        }

        char next() {
            char c = peek();
            pos++;
            return c;
        }

        void expect(char c) {
            if (next() != c) {
                pos--;
                throw error("expected '" + c + "'");
            }
        }

        Object value() {
            char c = peek();
            switch (c) {
                case '{':
                    return object();
                case '[':
                    return array();
                case '"':
                    return string();
                case 't':
                    word("true");
                    return Boolean.TRUE;
                case 'f':
                    word("false");
                    return Boolean.FALSE;
                case 'n':
                    word("null");
                    return null;
                default:
                    if (c == '-' || (c >= '0' && c <= '9')) {
                        return number();
                    }
                    throw error("unexpected character '" + c + "'");
            }
        }

        void word(String w) {
            if (!s.startsWith(w, pos)) {
                throw error("expected " + w);
            }
            pos += w.length();
        }

        Map<String, Object> object() {
            expect('{');
            Map<String, Object> m = new LinkedHashMap<String, Object>();
            ws();
            if (peek() == '}') {
                pos++;
                return m;
            }
            while (true) {
                ws();
                if (peek() != '"') {
                    throw error("expected a key");
                }
                String k = string();
                ws();
                expect(':');
                ws();
                if (m.containsKey(k)) {
                    throw error("duplicate key \"" + k + "\"");
                }
                m.put(k, value());
                ws();
                char c = next();
                if (c == '}') {
                    return m;
                }
                if (c != ',') {
                    pos--;
                    throw error("expected ',' or '}'");
                }
            }
        }

        List<Object> array() {
            expect('[');
            List<Object> l = new ArrayList<Object>();
            ws();
            if (peek() == ']') {
                pos++;
                return l;
            }
            while (true) {
                ws();
                l.add(value());
                ws();
                char c = next();
                if (c == ']') {
                    return l;
                }
                if (c != ',') {
                    pos--;
                    throw error("expected ',' or ']'");
                }
            }
        }

        String string() {
            expect('"');
            StringBuilder b = new StringBuilder();
            while (true) {
                char c = next();
                if (c == '"') {
                    return b.toString();
                }
                if (c < 0x20) {
                    pos--;
                    throw error("control character in a string");
                }
                if (c != '\\') {
                    b.append(c);
                    continue;
                }
                char e = next();
                switch (e) {
                    case '"':
                    case '\\':
                    case '/':
                        b.append(e);
                        break;
                    case 'n':
                        b.append('\n');
                        break;
                    case 'r':
                        b.append('\r');
                        break;
                    case 't':
                        b.append('\t');
                        break;
                    case 'b':
                        b.append('\b');
                        break;
                    case 'f':
                        b.append('\f');
                        break;
                    case 'u':
                        if (pos + 4 > s.length()) {
                            throw error("short \\u escape");
                        }
                        try {
                            b.append((char) Integer.parseInt(s.substring(pos, pos + 4), 16));
                        } catch (NumberFormatException ex) {
                            throw error("bad \\u escape");
                        }
                        pos += 4;
                        break;
                    default:
                        pos--;
                        throw error("bad escape '\\" + e + "'");
                }
            }
        }

        BigDecimal number() {
            int start = pos;
            if (peek() == '-') {
                pos++;
            }
            if (pos < s.length() && s.charAt(pos) == '0') {
                pos++;
            } else {
                digits();
            }
            if (pos < s.length() && s.charAt(pos) == '.') {
                pos++;
                digits();
            }
            if (pos < s.length() && (s.charAt(pos) == 'e' || s.charAt(pos) == 'E')) {
                pos++;
                if (pos < s.length() && (s.charAt(pos) == '+' || s.charAt(pos) == '-')) {
                    pos++;
                }
                digits();
            }
            return new BigDecimal(s.substring(start, pos));
        }

        void digits() {
            int d0 = pos;
            while (pos < s.length() && s.charAt(pos) >= '0' && s.charAt(pos) <= '9') {
                pos++;
            }
            if (pos == d0) {
                throw error("expected a digit");
            }
        }
    }
}
