package org.firstinspires.ftc.teamcode.logging;

/**
 * WPILOG 1.0 encoder into a byte buffer it owns. Integers are little-endian, and each record uses the fewest bytes for its
 * entry id, payload size, and timestamp, as Kinetic's own writer does, so equal input gives equal bytes.
 * <p>
 * A fixed buffer never allocates or throws: a write that does not fit is skipped and {@link #overflowed()} turns true.
 * <p>
 * A record is a length byte (bits 0-1 id length - 1, bits 2-3 size length - 1, bits 4-6 timestamp length - 1), the id, the
 * payload size, the timestamp (us), then the payload. Id 0 is the control entry: kind 0 Start, 1 Finish, 2 Set metadata.
 */
public final class WpilogWriter {
    public static final int VERSION = 0x0100;

    /** Entry types; {@code raw} holds one {@link LogRecord}. */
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

    /** @param growable true to grow on demand (allocates); false for the OpMode thread */
    public WpilogWriter(int capacity, boolean growable) {
        this.buf = new byte[Math.max(16, capacity)];
        this.growable = growable;
    }

    public static WpilogWriter growable() {
        return new WpilogWriter(4096, true);
    }

    /** The bytes written so far (0 to {@link #size()}); the array is reused. */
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

    public void clear() {
        len = 0;
        overflowed = false;
    }

    public byte[] toBytes() {
        byte[] out = new byte[len];
        System.arraycopy(buf, 0, out, 0, len);
        return out;
    }

    public void header(String extraHeader) {
        if (!room(12 + utf8Length(extraHeader))) {
            return;
        }
        putAscii("WPILOG");
        putUint(VERSION, 2);
        putLenString(extraHeader);
    }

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

    public void finish(int id, long us) {
        if (!recordHeader(0, 5, us)) {
            return;
        }
        putRaw((byte) 1);
        putUint(id, 4);
    }

    public void setMetadata(int id, String metadata, long us) {
        if (!recordHeader(0, 1 + 4 + 4 + utf8Length(metadata), us)) {
            return;
        }
        putRaw((byte) 2);
        putUint(id, 4);
        putLenString(metadata);
    }

    public void appendDouble(int id, long us, double v) {
        if (recordHeader(id, 8, us)) {
            putDouble(v);
        }
    }

    public void appendBoolean(int id, long us, boolean v) {
        if (recordHeader(id, 1, us)) {
            putRaw((byte) (v ? 1 : 0));
        }
    }

    public void appendString(int id, long us, String s) {
        if (recordHeader(id, utf8Length(s), us)) {
            putUtf8(s);
        }
    }

    /** The first {@code n} values. */
    public void appendDoubles(int id, long us, double[] v, int n) {
        if (recordHeader(id, 8 * n, us)) {
            for (int i = 0; i < n; i++) {
                putDouble(v[i]);
            }
        }
    }

    /** A {@code double[]} record [x, y, headingRad]. */
    public void appendPose(int id, long us, double xM, double yM, double headingRad) {
        if (recordHeader(id, 24, us)) {
            putDouble(xM);
            putDouble(yM);
            putDouble(headingRad);
        }
    }

    /** The first {@code n} strings. */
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

    public void appendRaw(int id, long us, byte[] b, int off, int n) {
        if (recordHeader(id, n, us)) {
            System.arraycopy(b, off, buf, len, n);
            len += n;
        }
    }

    /** A {@code Kinetic/Marks} record: {@code {"kind":..,"label":..[,"data":dataJson]}}. */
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
        int n = 0;
        int count = s == null ? 0 : s.length();
        for (int i = 0; i < count; i++) {
            int bytes = utf8Bytes(s, i);
            n += bytes;
            if (bytes == 4) {
                i++; // a surrogate pair
            }
        }
        return n;
    }

    /** The UTF-8 bytes of the character at {@code i}: 4 for a surrogate pair (two chars). */
    private static int utf8Bytes(String s, int i) {
        char c = s.charAt(i);
        if (c < 0x80) {
            return 1;
        }
        if (c < 0x800) {
            return 2;
        }
        boolean pair = Character.isHighSurrogate(c) && i + 1 < s.length() && Character.isLowSurrogate(s.charAt(i + 1));
        return pair ? 4 : 3;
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

    private void putDouble(double v) {
        putUint(Double.doubleToRawLongBits(v), 8);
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
        int count = s == null ? 0 : s.length();
        for (int i = 0; i < count; i++) {
            i = putChar(s, i);
        }
    }

    /** Writes the character at {@code i} as UTF-8; returns the index of its last char. */
    private int putChar(String s, int i) {
        char c = s.charAt(i);
        switch (utf8Bytes(s, i)) {
            case 1:
                buf[len++] = (byte) c;
                return i;
            case 2:
                buf[len++] = (byte) (0xC0 | (c >> 6));
                buf[len++] = (byte) (0x80 | (c & 0x3F));
                return i;
            case 3:
                buf[len++] = (byte) (0xE0 | (c >> 12));
                buf[len++] = (byte) (0x80 | ((c >> 6) & 0x3F));
                buf[len++] = (byte) (0x80 | (c & 0x3F));
                return i;
            default:
                int cp = Character.toCodePoint(c, s.charAt(i + 1));
                buf[len++] = (byte) (0xF0 | (cp >> 18));
                buf[len++] = (byte) (0x80 | ((cp >> 12) & 0x3F));
                buf[len++] = (byte) (0x80 | ((cp >> 6) & 0x3F));
                buf[len++] = (byte) (0x80 | (cp & 0x3F));
                return i + 1;
        }
    }

    /** The letter of a two-character JSON escape, or 0. */
    private static char jsonEscape(char c) {
        switch (c) {
            case '"':
            case '\\':
                return c;
            case '\n':
                return 'n';
            case '\r':
                return 'r';
            case '\t':
                return 't';
            default:
                return 0;
        }
    }

    /** The UTF-8 length of {@code s} as a JSON string literal, quotes included. */
    private static int jsonStringLength(String s) {
        int n = 2 + utf8Length(s);
        int count = s == null ? 0 : s.length();
        for (int i = 0; i < count; i++) {
            char c = s.charAt(i);
            if (jsonEscape(c) != 0) {
                n += 1;
            } else if (c < 0x20) {
                n += 5;
            }
        }
        return n;
    }

    private void putJsonString(String s) {
        putRaw((byte) '"');
        int count = s == null ? 0 : s.length();
        for (int i = 0; i < count; i++) {
            char c = s.charAt(i);
            char escape = jsonEscape(c);
            if (escape != 0) {
                putRaw((byte) '\\');
                putRaw((byte) escape);
            } else if (c < 0x20) {
                putAscii("\\u00");
                putRaw((byte) Character.forDigit(c >> 4, 16));
                putRaw((byte) Character.forDigit(c & 0xF, 16));
            } else {
                i = putChar(s, i);
            }
        }
        putRaw((byte) '"');
    }
}
