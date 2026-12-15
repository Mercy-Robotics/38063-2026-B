package org.firstinspires.ftc.shared.fieldmath;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Replaces one section of a {@code fieldlab.json} text and keeps every other byte (M2-PLAN.md 3.1): only the bytes of
 * that section's value change (or, for a new section, the bytes inserted into {@code values}). {@code values} must be an
 * object and stays one. The new section is written by {@link FieldLabJson#write(Object, int)} at the indent of its key's
 * line. {@link #replace} also lists every changed key against the old section, which is the FL-01 two-day repeat check.
 */
public final class FieldLabWriter {
    private FieldLabWriter() {
    }

    /** One changed leaf: its dotted path, the old and new values (null when absent), and the percent change of a number. */
    public static final class Change {
        public final String path;
        public final Object oldValue;
        public final Object newValue;
        /** (new - old) / |old| x 100 for two numbers with old not 0; NaN otherwise. */
        public final double pct;

        Change(String path, Object oldValue, Object newValue, double pct) {
            this.path = path;
            this.oldValue = oldValue;
            this.newValue = newValue;
            this.pct = pct;
        }

        @Override
        public String toString() {
            if (oldValue == null && newValue != null) {
                return path + ": added";
            }
            if (newValue == null && oldValue != null) {
                return path + ": removed";
            }
            String s = path + ": " + show(oldValue) + " -> " + show(newValue);
            if (!Double.isNaN(pct)) {
                s += " (" + (pct >= 0 ? "+" : "") + FieldLabJson.ratio(pct).toPlainString() + "%)";
            }
            return s;
        }

        private static String show(Object v) {
            if (v instanceof List) {
                return "[" + ((List<?>) v).size() + " items]";
            }
            if (v instanceof Map) {
                return "{...}";
            }
            return FieldLabJson.write(v);
        }
    }

    /** The edited text and the changes against the old section (empty for a new section). */
    public static final class Result {
        public final String text;
        public final boolean added;
        public final List<Change> changes;

        Result(String text, boolean added, List<Change> changes) {
            this.text = text;
            this.added = added;
            this.changes = changes;
        }

        /** One line per change, for the analyzer's console output. */
        public String report() {
            StringBuilder b = new StringBuilder();
            if (added) {
                b.append("new section\n");
            }
            for (Change c : changes) {
                b.append(c).append('\n');
            }
            return b.toString();
        }
    }

    /**
     * Puts {@code value} as section {@code section} of {@code values} in {@code fileText}. Throws
     * IllegalArgumentException when the text is not a {@code fieldlab.json} shape (an object with an object
     * {@code values}).
     */
    public static Result replace(String fileText, String section, Map<String, Object> value) {
        if (section == null || section.isEmpty()) {
            throw new IllegalArgumentException("a section name is needed");
        }
        int start = FieldLabJson.skipWs(fileText, 0);
        if (start >= fileText.length() || fileText.charAt(start) != '{') {
            throw new IllegalArgumentException("fieldlab.json: the top level must be an object");
        }
        FieldLabJson.ObjectScan root = FieldLabJson.scanObject(fileText, start);
        FieldLabJson.Member values = root.get(FieldLabKeys.VALUES);
        if (values == null || fileText.charAt(values.valueStart) != '{') {
            throw new IllegalArgumentException("fieldlab.json: values must be an object");
        }
        FieldLabJson.ObjectScan vs = FieldLabJson.scanObject(fileText, values.valueStart);
        FieldLabJson.Member old = vs.get(section);
        String out;
        Object oldValue = null;
        if (old != null) {
            oldValue = FieldLabJson.parse(fileText.substring(old.valueStart, old.valueEnd));
            int ind = lineIndent(fileText, old.keyStart);
            out = fileText.substring(0, old.valueStart) + FieldLabJson.write(value, ind)
                    + fileText.substring(old.valueEnd);
        } else if (vs.members.isEmpty()) {
            int ind = lineIndent(fileText, values.keyStart);
            StringBuilder b = new StringBuilder("{\n");
            spaces(b, ind + 2);
            FieldLabJson.writeString(b, section);
            b.append(": ").append(FieldLabJson.write(value, ind + 2)).append('\n');
            spaces(b, ind);
            b.append('}');
            out = fileText.substring(0, values.valueStart) + b + fileText.substring(vs.close + 1);
        } else {
            FieldLabJson.Member last = vs.members.get(vs.members.size() - 1);
            int ind = lineIndent(fileText, last.keyStart);
            StringBuilder b = new StringBuilder(",\n");
            spaces(b, ind);
            FieldLabJson.writeString(b, section);
            b.append(": ").append(FieldLabJson.write(value, ind));
            out = fileText.substring(0, last.valueEnd) + b + fileText.substring(last.valueEnd);
        }
        check(fileText, out, section, value);
        List<Change> changes = new ArrayList<Change>();
        if (old != null) {
            diff(section, oldValue, value, changes);
        }
        return new Result(out, old == null, changes);
    }

    /** Every changed leaf between two JSON values, under {@code path}. A {@code bins} list counts as one leaf. */
    public static List<Change> changes(String path, Object oldValue, Object newValue) {
        List<Change> out = new ArrayList<Change>();
        diff(path, oldValue, newValue, out);
        return out;
    }

    private static void diff(String path, Object a, Object b, List<Change> out) {
        if (a instanceof Map && b instanceof Map) {
            Map<?, ?> ma = (Map<?, ?>) a;
            Map<?, ?> mb = (Map<?, ?>) b;
            Set<Object> keys = new LinkedHashSet<Object>(ma.keySet());
            keys.addAll(mb.keySet());
            for (Object k : keys) {
                String p = path + "." + k;
                if (!ma.containsKey(k)) {
                    out.add(new Change(p, null, mb.get(k), Double.NaN));
                } else if (!mb.containsKey(k)) {
                    out.add(new Change(p, ma.get(k), null, Double.NaN));
                } else {
                    diff(p, ma.get(k), mb.get(k), out);
                }
            }
            return;
        }
        if (FieldLabJson.write(a).equals(FieldLabJson.write(b))) {
            return;
        }
        if (a instanceof List && b instanceof List && !path.endsWith("." + Distribution.BINS)
                && ((List<?>) a).size() == ((List<?>) b).size() && ((List<?>) a).size() <= 8) {
            List<?> la = (List<?>) a;
            List<?> lb = (List<?>) b;
            for (int i = 0; i < la.size(); i++) {
                diff(path + "[" + i + "]", la.get(i), lb.get(i), out);
            }
            return;
        }
        double pct = Double.NaN;
        if (a instanceof BigDecimal && b instanceof BigDecimal && ((BigDecimal) a).signum() != 0) {
            double x = ((BigDecimal) a).doubleValue();
            pct = (((BigDecimal) b).doubleValue() - x) / Math.abs(x) * 100;
        }
        out.add(new Change(path, a, b, pct));
    }

    /** Proves the edit: the new text parses, holds the new section, and is otherwise the old file's content. */
    @SuppressWarnings("unchecked")
    private static void check(String before, String after, String section, Map<String, Object> value) {
        Map<String, Object> expect = (Map<String, Object>) FieldLabJson.parse(before);
        Map<String, Object> vals = (Map<String, Object>) expect.get(FieldLabKeys.VALUES);
        Map<String, Object> copy = new LinkedHashMap<String, Object>(vals);
        copy.put(section, value);
        expect.put(FieldLabKeys.VALUES, copy);
        Object got = FieldLabJson.parse(after);
        if (!FieldLabJson.write(expect).equals(FieldLabJson.write(got))) {
            throw new IllegalStateException("FieldLabWriter: the edited text does not hold the expected content");
        }
    }

    /** Spaces at the start of the line holding {@code index}. */
    static int lineIndent(String text, int index) {
        int ls = text.lastIndexOf('\n', index - 1) + 1;
        int i = ls;
        while (i < text.length() && text.charAt(i) == ' ') {
            i++;
        }
        return i - ls;
    }

    private static void spaces(StringBuilder b, int n) {
        for (int i = 0; i < n; i++) {
            b.append(' ');
        }
    }
}
