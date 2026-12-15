package org.firstinspires.ftc.shared.fieldmath;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.math.BigDecimal;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * The typed read view of {@code data/fieldlab.json} (M2-PLAN.md 3.1, 3.3): {@code {"schema": 1, "note": ..., "values":
 * {section: {...}}}}. An absent section reads as null and an absent number as NaN, so every consumer can fall back to
 * its [est] default and say so. Immutable after parse.
 */
public final class FieldLabData {
    private static final Charset UTF8 = Charset.forName("UTF-8");

    private final String text;
    private final Map<String, Object> root;
    private final Map<String, Object> values;

    private FieldLabData(String text, Map<String, Object> root, Map<String, Object> values) {
        this.text = text;
        this.root = root;
        this.values = values;
    }

    /** {@link #find(File)} from the working folder. */
    public static File find() {
        return find(new File(System.getProperty("user.dir", ".")));
    }

    /** Walks up from {@code start} to the first folder holding {@code data/fieldlab.json}; null if none does. */
    public static File find(File start) {
        File d = start == null ? null : start.getAbsoluteFile();
        while (d != null) {
            File f = new File(d, FieldLabKeys.FILE);
            if (f.isFile()) {
                return f;
            }
            d = d.getParentFile();
        }
        return null;
    }

    /** Reads and parses a file (UTF-8). */
    public static FieldLabData load(File file) throws IOException {
        InputStream in = new FileInputStream(file);
        try {
            return parse(readAll(in));
        } finally {
            in.close();
        }
    }

    /** Reads a whole stream as UTF-8 text. */
    public static String readAll(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buf = new byte[8192];
        for (int n; (n = in.read(buf)) > 0; ) {
            out.write(buf, 0, n);
        }
        return new String(out.toByteArray(), UTF8);
    }

    /** Parses the file text; throws IllegalArgumentException unless it is a schema-1 object with an object {@code values}. */
    @SuppressWarnings("unchecked")
    public static FieldLabData parse(String text) {
        Object v = FieldLabJson.parse(text);
        if (!(v instanceof Map)) {
            throw new IllegalArgumentException("fieldlab.json: the top level must be an object");
        }
        Map<String, Object> root = (Map<String, Object>) v;
        Object schema = root.get(FieldLabKeys.SCHEMA);
        if (!(schema instanceof BigDecimal) || ((BigDecimal) schema).compareTo(BigDecimal.valueOf(
                FieldLabKeys.SCHEMA_VERSION)) != 0) {
            throw new IllegalArgumentException("fieldlab.json: schema must be " + FieldLabKeys.SCHEMA_VERSION + ", got "
                    + schema);
        }
        Object vals = root.get(FieldLabKeys.VALUES);
        if (!(vals instanceof Map)) {
            throw new IllegalArgumentException("fieldlab.json: values must be an object");
        }
        return new FieldLabData(text, root, (Map<String, Object>) vals);
    }

    /** The text this view was parsed from. */
    public String text() {
        return text;
    }

    /** The parsed top-level object (do not change it). */
    public Map<String, Object> root() {
        return Collections.unmodifiableMap(root);
    }

    public String note() {
        Object n = root.get(FieldLabKeys.NOTE);
        return n instanceof String ? (String) n : null;
    }

    /** True when {@code values} holds no section (the M2-desktop state). */
    public boolean isEmpty() {
        return values.isEmpty();
    }

    /** The section names present, in file order. */
    public List<String> sectionNames() {
        return new ArrayList<String>(values.keySet());
    }

    public boolean has(String section) {
        return values.get(section) instanceof Map;
    }

    /** The section, or null when it is absent. */
    @SuppressWarnings("unchecked")
    public Section section(String name) {
        Object s = values.get(name);
        if (!(s instanceof Map)) {
            return null;
        }
        Map<String, Object> m = (Map<String, Object>) s;
        Object meta = m.get(FieldLabKeys.Meta.KEY);
        return new Section(name, m, meta instanceof Map ? new Meta((Map<String, Object>) meta) : null);
    }

    /** "FieldLab FL-01 2027-01-03" for a present section, null for an absent one. */
    public String source(String section) {
        Section s = section(section);
        return s == null ? null : s.source();
    }

    /** One section, or an object inside one (a child keeps its section's name path and meta). */
    public static final class Section {
        private final String path;
        private final Map<String, Object> map;
        private final Meta meta;

        Section(String path, Map<String, Object> map, Meta meta) {
            this.path = path;
            this.map = map;
            this.meta = meta;
        }

        /** The dotted name, for example {@code txCostsMs} or {@code txCostsMs.ehTimeout}. */
        public String path() {
            return path;
        }

        /** The section's meta (a child returns its section's), or null when the file has none. */
        public Meta meta() {
            return meta;
        }

        /** The keys in file order ({@code meta} included at the section level). */
        public List<String> keys() {
            return new ArrayList<String>(map.keySet());
        }

        public boolean has(String key) {
            return map.containsKey(key);
        }

        /** The raw JSON value (do not change it). */
        public Object raw(String key) {
            return map.get(key);
        }

        /** The distribution under {@code key}, or null when absent or not a distribution. */
        public Distribution dist(String key) {
            Object v = map.get(key);
            return Distribution.isDistributionJson(v) ? Distribution.fromJson(v) : null;
        }

        /** The number under {@code key}, or NaN when absent or not a number. */
        public double number(String key) {
            Object v = map.get(key);
            return v instanceof BigDecimal ? ((BigDecimal) v).doubleValue() : Double.NaN;
        }

        /** The text under {@code key}, or null. */
        public String text(String key) {
            Object v = map.get(key);
            return v instanceof String ? (String) v : null;
        }

        /** The boolean under {@code key}, or null. */
        public Boolean bool(String key) {
            Object v = map.get(key);
            return v instanceof Boolean ? (Boolean) v : null;
        }

        /** A list of numbers under {@code key}, or null when absent or not all numbers. */
        public double[] numbers(String key) {
            Object v = map.get(key);
            if (!(v instanceof List)) {
                return null;
            }
            List<?> l = (List<?>) v;
            double[] out = new double[l.size()];
            for (int i = 0; i < out.length; i++) {
                if (!(l.get(i) instanceof BigDecimal)) {
                    return null;
                }
                out[i] = ((BigDecimal) l.get(i)).doubleValue();
            }
            return out;
        }

        /** The object under {@code key} as a child view, or null. */
        @SuppressWarnings("unchecked")
        public Section child(String key) {
            Object v = map.get(key);
            return v instanceof Map ? new Section(path + "." + key, (Map<String, Object>) v, meta) : null;
        }

        /** "FieldLab FL-01 2027-01-03" from the meta's method and date; "FieldLab (no meta)" without one. */
        public String source() {
            if (meta == null) {
                return "FieldLab (no meta)";
            }
            String method = meta.method();
            String card = method == null ? "FL-??" : method.indexOf('/') >= 0
                    ? method.substring(0, method.indexOf('/')) : method;
            return "FieldLab " + card + (meta.date() == null ? "" : " " + meta.date());
        }
    }

    /** A section's {@code meta} object. */
    public static final class Meta {
        private final Map<String, Object> map;

        Meta(Map<String, Object> map) {
            this.map = map;
        }

        private String s(String k) {
            Object v = map.get(k);
            return v instanceof String ? (String) v : null;
        }

        public String date() {
            return s(FieldLabKeys.Meta.DATE);
        }

        public String by() {
            return s(FieldLabKeys.Meta.BY);
        }

        public String field() {
            return s(FieldLabKeys.Meta.FIELD);
        }

        public String method() {
            return s(FieldLabKeys.Meta.METHOD);
        }

        public String sdk() {
            return s(FieldLabKeys.Meta.SDK);
        }

        public String hub() {
            return s(FieldLabKeys.Meta.HUB);
        }

        public String fieldlab() {
            return s(FieldLabKeys.Meta.FIELDLAB);
        }

        /** The sample count, or -1 when absent. */
        public long samples() {
            Object v = map.get(FieldLabKeys.Meta.SAMPLES);
            return v instanceof BigDecimal ? ((BigDecimal) v).longValue() : -1;
        }

        /** The raw files as {file, sha256} pairs, in file order (empty when absent). */
        public List<String[]> raw() {
            List<String[]> out = new ArrayList<String[]>();
            Object v = map.get(FieldLabKeys.Meta.RAW);
            if (v instanceof List) {
                for (Object o : (List<?>) v) {
                    if (o instanceof Map) {
                        Map<?, ?> m = (Map<?, ?>) o;
                        out.add(new String[]{String.valueOf(m.get(FieldLabKeys.Meta.RAW_FILE)),
                                String.valueOf(m.get(FieldLabKeys.Meta.RAW_SHA256))});
                    }
                }
            }
            return out;
        }

        /** The whole meta object, read-only. */
        public Map<String, Object> map() {
            return Collections.unmodifiableMap(map);
        }
    }
}
