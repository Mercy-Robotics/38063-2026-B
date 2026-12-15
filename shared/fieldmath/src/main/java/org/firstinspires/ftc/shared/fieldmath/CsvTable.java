package org.firstinspires.ftc.shared.fieldmath;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.Reader;
import java.io.StringReader;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The FieldLab card file format (M2-PLAN.md 3.1, 3.4): {@code # key=value} header lines, one column header line, then
 * comma rows, {@code \n} line ends. No quoting: a text cell never holds a comma or a line break (the writer turns a comma
 * into ';' and a line break into a space). A {@link Writer} on the hub buffers rows in preallocated primitive columns, so
 * a card times its work and writes the file after the timed part; the laptop reads a file with {@link #parse}.
 */
public final class CsvTable {
    /** Column types for {@link Writer}: a long, a double, or a text cell (stored by reference, never copied). */
    public static final char LONG = 'l';
    public static final char DOUBLE = 'd';
    public static final char TEXT = 's';

    private final Map<String, String> header;
    private final String[] columns;
    private final List<String[]> rows;

    private CsvTable(Map<String, String> header, String[] columns, List<String[]> rows) {
        this.header = header;
        this.columns = columns;
        this.rows = rows;
    }

    // ---------------------------------------------------------------------------------------------------- the reader

    /** Parses a whole file's text. */
    public static CsvTable parse(String text) {
        try {
            return read(new StringReader(text));
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Reads a card file: {@code # key=value} lines (a {@code #} line without '=' is a comment), then the column line,
     * then rows. Blank lines are skipped. A row with a different cell count than the column line is an error naming the
     * line. A file with no {@code #} lines (the FL-10 laptop files) is fine.
     */
    public static CsvTable read(Reader in) throws IOException {
        BufferedReader r = new BufferedReader(in);
        Map<String, String> header = new LinkedHashMap<String, String>();
        String[] columns = null;
        List<String[]> rows = new ArrayList<String[]>();
        int lineNo = 0;
        for (String line; (line = r.readLine()) != null; ) {
            lineNo++;
            if (line.endsWith("\r")) {
                line = line.substring(0, line.length() - 1);
            }
            if (line.trim().isEmpty()) {
                continue;
            }
            if (columns == null && line.startsWith("#")) {
                int eq = line.indexOf('=');
                if (eq > 0) {
                    String k = line.substring(1, eq).trim();
                    if (header.containsKey(k)) {
                        throw new IllegalArgumentException("csv line " + lineNo + ": header key '" + k + "' twice");
                    }
                    header.put(k, line.substring(eq + 1).trim());
                }
                continue;
            }
            String[] cells = split(line);
            if (columns == null) {
                columns = cells;
                continue;
            }
            if (cells.length != columns.length) {
                throw new IllegalArgumentException("csv line " + lineNo + ": " + cells.length + " cells, expected "
                        + columns.length);
            }
            rows.add(cells);
        }
        if (columns == null) {
            throw new IllegalArgumentException("csv: no column line");
        }
        return new CsvTable(header, columns, rows);
    }

    private static String[] split(String line) {
        List<String> out = new ArrayList<String>();
        int s = 0;
        for (int i = 0; i <= line.length(); i++) {
            if (i == line.length() || line.charAt(i) == ',') {
                out.add(line.substring(s, i).trim());
                s = i + 1;
            }
        }
        return out.toArray(new String[0]);
    }

    /** The header keys and values in file order (read-only). */
    public Map<String, String> header() {
        return Collections.unmodifiableMap(header);
    }

    /** A header value, or null. */
    public String header(String key) {
        return header.get(key);
    }

    /** The column names (a copy). */
    public String[] columns() {
        return columns.clone();
    }

    /** The index of a column; throws IllegalArgumentException when absent. */
    public int column(String name) {
        for (int i = 0; i < columns.length; i++) {
            if (columns[i].equals(name)) {
                return i;
            }
        }
        throw new IllegalArgumentException("csv: no column '" + name + "'");
    }

    public boolean hasColumn(String name) {
        for (String c : columns) {
            if (c.equals(name)) {
                return true;
            }
        }
        return false;
    }

    public int rowCount() {
        return rows.size();
    }

    public String cell(int row, int col) {
        return rows.get(row)[col];
    }

    public String cell(int row, String col) {
        return cell(row, column(col));
    }

    /** A long cell; an empty cell is an error. */
    public long longAt(int row, int col) {
        return Long.parseLong(cell(row, col));
    }

    public long longAt(int row, String col) {
        return longAt(row, column(col));
    }

    /** A double cell; an empty cell reads NaN. */
    public double doubleAt(int row, int col) {
        String c = cell(row, col);
        return c.isEmpty() ? Double.NaN : Double.parseDouble(c);
    }

    public double doubleAt(int row, String col) {
        return doubleAt(row, column(col));
    }

    // ---------------------------------------------------------------------------------------------------- the writer

    /**
     * The hub writer: rows buffered in preallocated typed columns. {@link #row()}, the {@code set} calls, and
     * {@link #dropped()} never allocate, so they may sit inside a timed loop; {@link #write} runs after the timed part.
     * Not thread-safe. A full buffer drops the row (counted) instead of growing.
     */
    public static final class Writer {
        private final String[] names;
        private final char[] types;
        private final long[][] longs;
        private final double[][] doubles;
        private final String[][] texts;
        private final int capacity;
        private int size;
        private int current = -1;
        private long dropped;

        /** {@code types[i]} is {@link #LONG}, {@link #DOUBLE}, or {@link #TEXT}; {@code capacity} rows are allocated now. */
        public Writer(String[] columns, char[] types, int capacity) {
            if (columns.length != types.length) {
                throw new IllegalArgumentException("one type per column");
            }
            if (capacity < 0) {
                throw new IllegalArgumentException("capacity must not be negative");
            }
            this.names = columns.clone();
            this.types = types.clone();
            this.capacity = capacity;
            longs = new long[columns.length][];
            doubles = new double[columns.length][];
            texts = new String[columns.length][];
            for (int c = 0; c < columns.length; c++) {
                switch (types[c]) {
                    case LONG:
                        longs[c] = new long[capacity];
                        break;
                    case DOUBLE:
                        doubles[c] = new double[capacity];
                        break;
                    case TEXT:
                        texts[c] = new String[capacity];
                        break;
                    default:
                        throw new IllegalArgumentException("unknown column type '" + types[c] + "'");
                }
            }
        }

        /** Starts a row and returns its index, or -1 (and counts a dropped row) when full. Cells start empty. */
        public int row() {
            if (size >= capacity) {
                dropped++;
                current = -1;
                return -1;
            }
            current = size++;
            for (int c = 0; c < names.length; c++) {
                if (types[c] == LONG) {
                    longs[c][current] = 0;
                } else if (types[c] == DOUBLE) {
                    doubles[c][current] = Double.NaN;
                } else {
                    texts[c][current] = null;
                }
            }
            return current;
        }

        /** Sets a long cell of the current row (ignored after a dropped row). */
        public Writer set(int col, long v) {
            if (current >= 0) {
                if (types[col] == LONG) {
                    longs[col][current] = v;
                } else if (types[col] == DOUBLE) {
                    doubles[col][current] = v;
                } else {
                    throw new IllegalArgumentException("column " + names[col] + " is text");
                }
            }
            return this;
        }

        /** Sets a double cell of the current row (a long column takes the value rounded toward zero). */
        public Writer set(int col, double v) {
            if (current >= 0) {
                if (types[col] == DOUBLE) {
                    doubles[col][current] = v;
                } else if (types[col] == LONG) {
                    longs[col][current] = (long) v;
                } else {
                    throw new IllegalArgumentException("column " + names[col] + " is text");
                }
            }
            return this;
        }

        /** Sets a text cell of the current row (the reference is kept; pass constants inside a timed loop). */
        public Writer set(int col, String v) {
            if (current >= 0) {
                if (types[col] != TEXT) {
                    throw new IllegalArgumentException("column " + names[col] + " is not text");
                }
                texts[col][current] = v;
            }
            return this;
        }

        public int size() {
            return size;
        }

        public int capacity() {
            return capacity;
        }

        /** Rows lost to a full buffer. */
        public long dropped() {
            return dropped;
        }

        /** Forgets every row (the arrays are kept). */
        public void clear() {
            size = 0;
            current = -1;
            dropped = 0;
        }

        public int columnCount() {
            return names.length;
        }

        /**
         * Writes the header lines (in map order), the column line, and every row. A NaN double and a null text are
         * written as an empty cell. Allocates; call it after the timed part.
         */
        public void write(java.io.Writer out, Map<String, String> header) throws IOException {
            if (header != null) {
                for (Map.Entry<String, String> e : header.entrySet()) {
                    String k = e.getKey();
                    if (k.isEmpty() || k.indexOf('=') >= 0 || k.indexOf('\n') >= 0 || k.indexOf(',') >= 0) {
                        throw new IllegalArgumentException("bad header key '" + k + "'");
                    }
                    out.write("# " + k + "=" + clean(e.getValue()) + "\n");
                }
            }
            StringBuilder b = new StringBuilder();
            for (int c = 0; c < names.length; c++) {
                if (c > 0) {
                    b.append(',');
                }
                b.append(names[c]);
            }
            b.append('\n');
            out.write(b.toString());
            for (int r = 0; r < size; r++) {
                b.setLength(0);
                for (int c = 0; c < names.length; c++) {
                    if (c > 0) {
                        b.append(',');
                    }
                    if (types[c] == LONG) {
                        b.append(longs[c][r]);
                    } else if (types[c] == DOUBLE) {
                        double d = doubles[c][r];
                        if (!Double.isNaN(d)) {
                            b.append(d);
                        }
                    } else if (texts[c][r] != null) {
                        b.append(clean(texts[c][r]));
                    }
                }
                b.append('\n');
                out.write(b.toString());
            }
            out.flush();
        }

        /** The whole file as text. */
        public String toText(Map<String, String> header) {
            java.io.StringWriter w = new java.io.StringWriter();
            try {
                write(w, header);
            } catch (IOException e) {
                throw new IllegalStateException(e);
            }
            return w.toString();
        }

        private static String clean(String s) {
            return s == null ? "" : s.replace(',', ';').replace('\n', ' ').replace('\r', ' ');
        }
    }

    /** Convenience: a header map in the order given ({@code key, value, key, value, ...}). */
    public static Map<String, String> header(String... keyValues) {
        if (keyValues.length % 2 != 0) {
            throw new IllegalArgumentException("header needs key, value pairs");
        }
        Map<String, String> m = new LinkedHashMap<String, String>();
        for (int i = 0; i < keyValues.length; i += 2) {
            m.put(keyValues[i], keyValues[i + 1]);
        }
        return m;
    }
}
