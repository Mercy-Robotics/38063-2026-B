package org.firstinspires.ftc.teamcode.logging;

/**
 * Pure WPILOG 1.0 encoder (KINETIC-PLAN.md 22, M1-PLAN.md 6.1 and G5): writes the file header, control records, and data
 * records into a byte buffer it owns. All integers are little-endian; each record uses the fewest bytes for its entry id,
 * payload size, and timestamp, the same choice Kinetic's own writer makes, so equal input gives equal bytes.
 * <p>
 * Two uses: the input log encodes one loop into a fixed buffer on the OpMode thread (no allocation: strings are encoded
 * character by character, never through {@code getBytes}); tests and tools use a growable buffer. A fixed buffer never
 * throws when it runs out of room: the write is skipped and {@link #overflowed()} turns true, so the caller drops the
 * whole loop and counts it.
 * <p>
 * The format: the 6 bytes {@code WPILOG}, version 0x0100 (minor byte first), a 4-byte length and that many bytes of
 * extra-header text; then records. A record is a length byte (bits 0-1 entry id length - 1, bits 2-3 payload size length
 * - 1, bits 4-6 timestamp length - 1), the entry id, the payload size, the timestamp in microseconds, then the payload.
 * Entry id 0 is the control entry: kind 0 Start (id, name, type, metadata), 1 Finish (id), 2 Set metadata (id, metadata).
 * Moved to {@code shared/fieldmath} when FieldLab starts (G5).
 */
public final class WpilogWriter {
    /** WPILOG version 1.0, as written (minor byte first). */
    public static final int VERSION = 0x0100;

    /** Entry types Queen Bee writes (KINETIC-PLAN.md 22). {@code raw} holds one fixed-layout {@link LogRecord}. */
    public static final String TYPE_DOUBLE = "double";
    public static final String TYPE_BOOLEAN = "boolean";
    public static final String TYPE_STRING = "string";
    public static final String TYPE_DOUBLE_ARRAY = "double[]";
    public static final String TYPE_STRING_ARRAY = "string[]";
    public static final String TYPE_RAW = "raw";

    private byte[] buf;
    private int len;
    private final boolean growable;
    private boolean overflowed;

    /**
     * @param capacity starting size in bytes
     * @param growable true to grow on demand (tests, tools, replay output); false for the OpMode thread
     */
    public WpilogWriter(int capacity, boolean growable) {
        this.buf = new byte[Math.max(16, capacity)];
        this.growable = growable;
    }

    /** A growable writer for tests and tools. */
    public static WpilogWriter growable() {
        return new WpilogWriter(4096, true);
    }

    /** The bytes written so far (valid from 0 to {@link #size()}). The array is reused; copy it to keep it. */
    public byte[] buffer() {
        return buf;
    }

    public int size() {
        return len;
    }

    /** True when a fixed buffer ran out of room since the last {@link #clear()}; the content is then incomplete. */
    public boolean overflowed() {
        return overflowed;
    }

    /** Empties the buffer and clears the overflow flag. */
    public void clear() {
        len = 0;
        overflowed = false;
    }

    /** Moves the end back to {@code size} (drops what was written after it); used to undo a partial write. */
    public void truncate(int size) {
        if (size >= 0 && size <= len) {
            len = size;
        }
    }

    /** A copy of the bytes written so far. Allocates; not for the OpMode thread. */
    public byte[] toBytes() {
        byte[] out = new byte[len];
        System.arraycopy(buf, 0, out, 0, len);
        return out;
    }

    // ------------------------------------------------------------------------------------------------ file header

    /** Writes the file header with {@code extraHeader} as UTF-8 text. Call once, first. */
    public void header(String extraHeader) {
        if (!room(12 + utf8Length(extraHeader))) {
            return;
        }
        putRaw((byte) 'W');
        putRaw((byte) 'P');
        putRaw((byte) 'I');
        putRaw((byte) 'L');
        putRaw((byte) 'O');
        putRaw((byte) 'G');
        putUint(VERSION, 2);
        putLenString(extraHeader);
    }

    // ------------------------------------------------------------------------------------------------ control records

    /** Starts entry {@code id} (1 or more) with its name, type, and metadata text (empty for none). */
    public void start(int id, String name, String type, String metadata, long us) {
        int payload = 1 + 4 + 4 + utf8Length(name) + 4 + utf8Length(type) + 4 + utf8Length(metadata);
        if (!recordHeader(0, payload, us)) {
            return;
        }
        putRaw((byte) 0);
        putUint(id, 4);
        putLenString(name);
        putLenString(type);
        putLenString(metadata);
    }

    /** Finishes entry {@code id}. */
    public void finish(int id, long us) {
        if (!recordHeader(0, 5, us)) {
            return;
        }
        putRaw((byte) 1);
        putUint(id, 4);
    }

    /** Replaces entry {@code id}'s metadata. */
    public void setMetadata(int id, String metadata, long us) {
        if (!recordHeader(0, 1 + 4 + 4 + utf8Length(metadata), us)) {
            return;
        }
        putRaw((byte) 2);
        putUint(id, 4);
        putLenString(metadata);
    }

    // ------------------------------------------------------------------------------------------------ data records

    public void appendDouble(int id, long us, double v) {
        if (recordHeader(id, 8, us)) {
            putLong(Double.doubleToRawLongBits(v));
        }
    }

    public void appendBoolean(int id, long us, boolean v) {
        if (recordHeader(id, 1, us)) {
            putRaw((byte) (v ? 1 : 0));
        }
    }

    /** A string record (UTF-8, no length prefix: the payload size is the length). */
    public void appendString(int id, long us, String s) {
        if (recordHeader(id, utf8Length(s), us)) {
            putUtf8(s);
        }
    }

    /** A {@code double[]} record of the first {@code n} values. */
    public void appendDoubles(int id, long us, double[] v, int n) {
        if (recordHeader(id, 8 * n, us)) {
            for (int i = 0; i < n; i++) {
                putLong(Double.doubleToRawLongBits(v[i]));
            }
        }
    }

    /** A pose record {@code double[] [x, y, headingRad]} (KINETIC-PLAN.md 22), without an array. */
    public void appendPose(int id, long us, double xM, double yM, double headingRad) {
        if (recordHeader(id, 24, us)) {
            putLong(Double.doubleToRawLongBits(xM));
            putLong(Double.doubleToRawLongBits(yM));
            putLong(Double.doubleToRawLongBits(headingRad));
        }
    }

    /** A {@code string[]} record: a 4-byte count, then each string as a 4-byte length and UTF-8 bytes. */
    public void appendStrings(int id, long us, String[] v, int n) {
        int size = 4;
        for (int i = 0; i < n; i++) {
            size += 4 + utf8Length(v[i]);
        }
        if (recordHeader(id, size, us)) {
            putUint(n, 4);
            for (int i = 0; i < n; i++) {
                putLenString(v[i]);
            }
        }
    }

    /** A raw record holding {@code b[off, off + n)} (one fixed-layout {@link LogRecord}). */
    public void appendRaw(int id, long us, byte[] b, int off, int n) {
        if (recordHeader(id, n, us)) {
            System.arraycopy(b, off, buf, len, n);
            len += n;
        }
    }

    /**
     * A {@code Kinetic/Marks} record: the JSON {@code {"kind":..,"label":..}} (KINETIC-PLAN.md 22), with {@code dataJson}
     * as the {@code data} member when it is not null (it must already be a JSON object). Encoded without allocation.
     */
    public void appendMark(int id, long us, String kind, String label, String dataJson) {
        int size = 8 + jsonStringLength(kind) + 9 + jsonStringLength(label) + 1;
        if (dataJson != null) {
            size += 8 + utf8Length(dataJson);
        }
        if (!recordHeader(id, size, us)) {
            return;
        }
        putAscii("{\"kind\":");
        putJsonString(kind);
        putAscii(",\"label\":");
        putJsonString(label);
        if (dataJson != null) {
            putAscii(",\"data\":");
            putUtf8(dataJson);
        }
        putRaw((byte) '}');
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** The fewest bytes (1 to {@code max}) that hold the unsigned value {@code v}. */
    static int byteLength(long v, int max) {
        int n = 1;
        long rest = v >>> 8;
        while (rest != 0 && n < max) {
            n++;
            rest >>>= 8;
        }
        return n;
    }

    /** The UTF-8 length of {@code s} (null counts as empty). */
    public static int utf8Length(String s) {
        if (s == null) {
            return 0;
        }
        int n = 0;
        int count = s.length();
        for (int i = 0; i < count; i++) {
            char c = s.charAt(i);
            if (c < 0x80) {
                n += 1;
            } else if (c < 0x800) {
                n += 2;
            } else if (Character.isHighSurrogate(c) && i + 1 < count && Character.isLowSurrogate(s.charAt(i + 1))) {
                n += 4;
                i++;
            } else {
                n += 3;
            }
        }
        return n;
    }

    private boolean recordHeader(int id, int payload, long us) {
        if (us < 0) {
            us = 0;
        }
        int idLen = byteLength(id, 4);
        int sizeLen = byteLength(payload, 4);
        int tsLen = byteLength(us, 8);
        if (!room(1 + idLen + sizeLen + tsLen + payload)) {
            return false;
        }
        putRaw((byte) ((idLen - 1) | ((sizeLen - 1) << 2) | ((tsLen - 1) << 4)));
        putUint(id, idLen);
        putUint(payload, sizeLen);
        putUint(us, tsLen);
        return true;
    }

    private boolean room(int n) {
        if (overflowed) {
            return false;
        }
        if (len + n <= buf.length) {
            return true;
        }
        if (!growable) {
            overflowed = true;
            return false;
        }
        int size = buf.length * 2;
        while (size < len + n) {
            size *= 2;
        }
        byte[] next = new byte[size];
        System.arraycopy(buf, 0, next, 0, len);
        buf = next;
        return true;
    }

    private void putRaw(byte b) {
        buf[len++] = b;
    }

    private void putUint(long v, int n) {
        for (int i = 0; i < n; i++) {
            buf[len++] = (byte) (v >>> (8 * i));
        }
    }

    private void putLong(long v) {
        putUint(v, 8);
    }

    private void putLenString(String s) {
        putUint(utf8Length(s), 4);
        putUtf8(s);
    }

    private void putAscii(String s) {
        for (int i = 0; i < s.length(); i++) {
            buf[len++] = (byte) s.charAt(i);
        }
    }

    private void putUtf8(String s) {
        if (s == null) {
            return;
        }
        int count = s.length();
        for (int i = 0; i < count; i++) {
            char c = s.charAt(i);
            if (c < 0x80) {
                buf[len++] = (byte) c;
            } else if (c < 0x800) {
                buf[len++] = (byte) (0xC0 | (c >> 6));
                buf[len++] = (byte) (0x80 | (c & 0x3F));
            } else if (Character.isHighSurrogate(c) && i + 1 < count && Character.isLowSurrogate(s.charAt(i + 1))) {
                int cp = Character.toCodePoint(c, s.charAt(++i));
                buf[len++] = (byte) (0xF0 | (cp >> 18));
                buf[len++] = (byte) (0x80 | ((cp >> 12) & 0x3F));
                buf[len++] = (byte) (0x80 | ((cp >> 6) & 0x3F));
                buf[len++] = (byte) (0x80 | (cp & 0x3F));
            } else {
                buf[len++] = (byte) (0xE0 | (c >> 12));
                buf[len++] = (byte) (0x80 | ((c >> 6) & 0x3F));
                buf[len++] = (byte) (0x80 | (c & 0x3F));
            }
        }
    }

    /** The UTF-8 length of {@code s} as a JSON string literal, quotes included. */
    static int jsonStringLength(String s) {
        if (s == null) {
            return 2;
        }
        int n = 2;
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '"' || c == '\\' || c == '\n' || c == '\r' || c == '\t') {
                n += 2;
            } else if (c < 0x20) {
                n += 6;
            } else if (c < 0x80) {
                n += 1;
            } else if (c < 0x800) {
                n += 2;
            } else if (Character.isHighSurrogate(c) && i + 1 < s.length() && Character.isLowSurrogate(s.charAt(i + 1))) {
                n += 4;
                i++;
            } else {
                n += 3;
            }
        }
        return n;
    }

    private void putJsonString(String s) {
        putRaw((byte) '"');
        if (s != null) {
            for (int i = 0; i < s.length(); i++) {
                char c = s.charAt(i);
                if (c == '"' || c == '\\') {
                    putRaw((byte) '\\');
                    putRaw((byte) c);
                } else if (c == '\n') {
                    putAscii("\\n");
                } else if (c == '\r') {
                    putAscii("\\r");
                } else if (c == '\t') {
                    putAscii("\\t");
                } else if (c < 0x20) {
                    putAscii("\\u00");
                    putRaw((byte) Character.forDigit(c >> 4, 16));
                    putRaw((byte) Character.forDigit(c & 0xF, 16));
                } else if (c < 0x80) {
                    putRaw((byte) c);
                } else if (Character.isHighSurrogate(c) && i + 1 < s.length()
                        && Character.isLowSurrogate(s.charAt(i + 1))) {
                    int cp = Character.toCodePoint(c, s.charAt(++i));
                    putRaw((byte) (0xF0 | (cp >> 18)));
                    putRaw((byte) (0x80 | ((cp >> 12) & 0x3F)));
                    putRaw((byte) (0x80 | ((cp >> 6) & 0x3F)));
                    putRaw((byte) (0x80 | (cp & 0x3F)));
                } else if (c < 0x800) {
                    putRaw((byte) (0xC0 | (c >> 6)));
                    putRaw((byte) (0x80 | (c & 0x3F)));
                } else {
                    putRaw((byte) (0xE0 | (c >> 12)));
                    putRaw((byte) (0x80 | ((c >> 6) & 0x3F)));
                    putRaw((byte) (0x80 | (c & 0x3F)));
                }
            }
        }
        putRaw((byte) '"');
    }
}
