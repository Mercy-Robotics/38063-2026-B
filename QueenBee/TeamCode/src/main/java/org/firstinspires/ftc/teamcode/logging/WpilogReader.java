package org.firstinspires.ftc.teamcode.logging;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.TreeMap;

/**
 * Pure WPILOG 1.0 reader (KINETIC-PLAN.md 22, G5), the inverse of {@link WpilogWriter}: reads a whole file into entries
 * and records, in file order. A file cut off inside a record (a power loss) is read up to the last whole record and marked
 * {@link Log#truncated}; a record that does not fit its entry is counted in {@link Log#badRecords}, never thrown.
 * <p>
 * Used by replay and tests on the laptop, never on the OpMode thread (it allocates per record).
 */
public final class WpilogReader {
    private WpilogReader() {
    }

    /** A file the reader refuses (not WPILOG, another version, or a cut-off header). */
    public static final class FormatException extends Exception {
        private static final long serialVersionUID = 1L;

        public FormatException(String message) {
            super(message);
        }
    }

    /** One timestamped data record of an entry. */
    public static final class Record {
        public final Entry entry;
        public final long us;
        public final byte[] payload;

        Record(Entry entry, long us, byte[] payload) {
            this.entry = entry;
            this.us = us;
            this.payload = payload;
        }

        public double asDouble() {
            return Double.longBitsToDouble(readLong(payload, 0));
        }

        public boolean asBoolean() {
            return payload.length > 0 && payload[0] != 0;
        }

        public String asString() {
            return new String(payload, StandardCharsets.UTF_8);
        }

        public double[] asDoubles() {
            double[] out = new double[payload.length / 8];
            for (int i = 0; i < out.length; i++) {
                out[i] = Double.longBitsToDouble(readLong(payload, 8 * i));
            }
            return out;
        }

        public String[] asStrings() {
            int count = (int) readUint(payload, 0, 4);
            String[] out = new String[count];
            int at = 4;
            for (int i = 0; i < count; i++) {
                int n = (int) readUint(payload, at, 4);
                at += 4;
                out[i] = new String(payload, at, n, StandardCharsets.UTF_8);
                at += n;
            }
            return out;
        }
    }

    /** One entry: its Start record and the data records that follow until its Finish (if any). */
    public static final class Entry {
        public final int id;
        public final String name;
        public final String type;
        /** The latest metadata (a Set metadata record replaces it). */
        public String metadata;
        public final long startUs;
        /** -1 when the file never finishes the entry. */
        public long finishUs = -1;
        public final List<Record> records = new ArrayList<>();

        Entry(int id, String name, String type, String metadata, long startUs) {
            this.id = id;
            this.name = name;
            this.type = type;
            this.metadata = metadata;
            this.startUs = startUs;
        }
    }

    /** A whole file. */
    public static final class Log {
        public int version;
        public String extraHeader;
        /** Entries in the order of their Start records. */
        public final List<Entry> entries = new ArrayList<>();
        /** Every data record in file order. */
        public final List<Record> records = new ArrayList<>();
        /** Data records for an entry that is not open, payloads that do not fit the type, malformed control records. */
        public int badRecords;
        /** True when the file ends inside a record. */
        public boolean truncated;

        /** The first entry with this name, or null. */
        public Entry entry(String name) {
            for (Entry e : entries) {
                if (e.name.equals(name)) {
                    return e;
                }
            }
            return null;
        }

        public List<Entry> entriesView() {
            return Collections.unmodifiableList(entries);
        }
    }

    /** Reads {@code data[0, length)} as one WPILOG file. */
    public static Log read(byte[] data, int length) throws FormatException {
        if (length < 6 || data[0] != 'W' || data[1] != 'P' || data[2] != 'I' || data[3] != 'L' || data[4] != 'O'
                || data[5] != 'G') {
            throw new FormatException("not a WPILOG file: it does not start with the WPILOG header");
        }
        if (length < 12) {
            throw new FormatException("WPILOG file cut off inside its header");
        }
        Log file = new Log();
        file.version = (int) readUint(data, 6, 2);
        if (file.version != WpilogWriter.VERSION) {
            throw new FormatException("WPILOG version " + (file.version >> 8) + "." + (file.version & 0xFF)
                    + " is not 1.0");
        }
        int extraLen = (int) readUint(data, 8, 4);
        if (extraLen < 0 || 12 + extraLen > length) {
            throw new FormatException("WPILOG file cut off inside its header");
        }
        file.extraHeader = new String(data, 12, extraLen, StandardCharsets.UTF_8);

        TreeMap<Integer, Entry> open = new TreeMap<>();
        int at = 12 + extraLen;
        while (at < length) {
            int lens = data[at] & 0xFF;
            int idLen = (lens & 0x3) + 1;
            int sizeLen = ((lens >> 2) & 0x3) + 1;
            int tsLen = ((lens >> 4) & 0x7) + 1;
            int headLen = 1 + idLen + sizeLen + tsLen;
            if (at + headLen > length) {
                file.truncated = true;
                break;
            }
            int id = (int) readUint(data, at + 1, idLen);
            long size = readUint(data, at + 1 + idLen, sizeLen);
            long us = readUint(data, at + 1 + idLen + sizeLen, tsLen);
            int start = at + headLen;
            if (size > length - start) {
                file.truncated = true;
                break;
            }
            int n = (int) size;
            at = start + n;
            if (id != 0) {
                Entry e = open.get(id);
                if (e == null || !fits(e.type, data, start, n)) {
                    file.badRecords++;
                    continue;
                }
                byte[] payload = new byte[n];
                System.arraycopy(data, start, payload, 0, n);
                Record r = new Record(e, us, payload);
                e.records.add(r);
                file.records.add(r);
                continue;
            }
            if (n < 5) {
                file.badRecords++;
                continue;
            }
            int kind = data[start] & 0xFF;
            int target = (int) readUint(data, start + 1, 4);
            if (kind == 0) {
                String[] s = lenStrings(data, start + 5, start + n, 3);
                if (s == null || target == 0 || open.containsKey(target)) {
                    file.badRecords++;
                    continue;
                }
                Entry e = new Entry(target, s[0], s[1], s[2], us);
                file.entries.add(e);
                open.put(target, e);
            } else if (kind == 1) {
                Entry e = open.remove(target);
                if (e == null) {
                    file.badRecords++;
                } else {
                    e.finishUs = us;
                }
            } else if (kind == 2) {
                Entry e = open.get(target);
                String[] s = lenStrings(data, start + 5, start + n, 1);
                if (e == null || s == null) {
                    file.badRecords++;
                } else {
                    e.metadata = s[0];
                }
            } else {
                file.badRecords++;
            }
        }
        return file;
    }

    public static Log read(byte[] data) throws FormatException {
        return read(data, data.length);
    }

    private static boolean fits(String type, byte[] data, int start, int n) {
        switch (type) {
            case WpilogWriter.TYPE_DOUBLE:
            case "int64":
                return n == 8;
            case WpilogWriter.TYPE_BOOLEAN:
                return n == 1;
            case WpilogWriter.TYPE_DOUBLE_ARRAY:
            case "int64[]":
                return n % 8 == 0;
            case WpilogWriter.TYPE_STRING_ARRAY:
                return lenStringsFit(data, start, start + n);
            default:
                return true;
        }
    }

    private static boolean lenStringsFit(byte[] data, int at, int end) {
        if (end - at < 4) {
            return false;
        }
        long count = readUint(data, at, 4);
        at += 4;
        for (long i = 0; i < count; i++) {
            if (end - at < 4) {
                return false;
            }
            long n = readUint(data, at, 4);
            at += 4;
            if (n > end - at) {
                return false;
            }
            at += (int) n;
        }
        return at == end;
    }

    private static String[] lenStrings(byte[] data, int at, int end, int count) {
        String[] out = new String[count];
        for (int i = 0; i < count; i++) {
            if (end - at < 4) {
                return null;
            }
            long n = readUint(data, at, 4);
            at += 4;
            if (n > end - at) {
                return null;
            }
            out[i] = new String(data, at, (int) n, StandardCharsets.UTF_8);
            at += (int) n;
        }
        return out;
    }

    /** Little-endian unsigned integer of {@code n} bytes (1 to 8) at {@code at}. */
    static long readUint(byte[] b, int at, int n) {
        long v = 0;
        for (int i = n - 1; i >= 0; i--) {
            v = (v << 8) | (b[at + i] & 0xFFL);
        }
        return v;
    }

    static long readLong(byte[] b, int at) {
        return readUint(b, at, 8);
    }
}
