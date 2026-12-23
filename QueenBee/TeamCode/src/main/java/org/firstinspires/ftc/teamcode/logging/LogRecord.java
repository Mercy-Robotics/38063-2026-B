package org.firstinspires.ftc.teamcode.logging;

import java.util.Arrays;

/**
 * The fixed-layout record buffer every Inputs and Outputs class writes to and reads from: big-endian, doubles as raw bits
 * (a replayed value is bit-identical), no allocation per loop.
 * <p>
 * Never throws on the loop path: a write past the end is dropped and sets {@link #overflowed()}; a read past the end
 * returns 0 and sets {@link #underflowed()}.
 */
public final class LogRecord {
    private static final int DEFAULT_CAPACITY = 16 * 1024;

    private final byte[] buf;
    private int pos;
    private int limit;
    private boolean overflow;
    private boolean underflow;
    private boolean reading;

    public LogRecord() {
        this(DEFAULT_CAPACITY);
    }

    public LogRecord(int capacity) {
        buf = new byte[capacity];
    }

    /** Empties the record for writing. */
    public void clear() {
        pos = 0;
        limit = 0;
        overflow = false;
        underflow = false;
        reading = false;
    }

    /** Ends writing and starts reading from the first byte. */
    public void flip() {
        limit = pos;
        pos = 0;
        underflow = false;
        reading = true;
    }

    /** Starts reading again from the first byte. */
    public void rewind() {
        pos = 0;
        underflow = false;
    }

    /** Bytes written (while writing) or readable (after {@link #flip}). */
    public int length() {
        return reading ? limit : pos;
    }

    public int position() {
        return pos;
    }

    /** The backing bytes; {@link #length()} of them are live. */
    public byte[] bytes() {
        return buf;
    }

    /** Loads {@code n} bytes for reading (replay). Bytes past the capacity are dropped and flag an overflow. */
    public void load(byte[] src, int off, int n) {
        clear();
        int m = Math.min(n, buf.length);
        System.arraycopy(src, off, buf, 0, m);
        overflow = m < n;
        limit = m;
        reading = true;
    }

    public boolean overflowed() {
        return overflow;
    }

    public boolean underflowed() {
        return underflow;
    }

    public void putByte(int v) {
        if (pos + 1 > buf.length) {
            overflow = true;
            return;
        }
        buf[pos++] = (byte) v;
    }

    public void putBool(boolean v) {
        putByte(v ? 1 : 0);
    }

    public void putInt(int v) {
        if (pos + 4 > buf.length) {
            overflow = true;
            return;
        }
        buf[pos++] = (byte) (v >>> 24);
        buf[pos++] = (byte) (v >>> 16);
        buf[pos++] = (byte) (v >>> 8);
        buf[pos++] = (byte) v;
    }

    public void putLong(long v) {
        if (pos + 8 > buf.length) {
            overflow = true;
            return;
        }
        for (int s = 56; s >= 0; s -= 8) {
            buf[pos++] = (byte) (v >>> s);
        }
    }

    /** A double as its raw bits (NaN payloads kept). */
    public void putDouble(double v) {
        putLong(Double.doubleToRawLongBits(v));
    }

    /** An enum as its ordinal in one byte (so under 128 values), -1 for null. */
    public void putEnum(Enum<?> v) {
        putByte(v == null ? -1 : v.ordinal());
    }

    public void putDoubles(double[] a, int n) {
        for (int i = 0; i < n; i++) {
            putDouble(a[i]);
        }
    }

    public void putInts(int[] a, int n) {
        for (int i = 0; i < n; i++) {
            putInt(a[i]);
        }
    }

    public void putLongs(long[] a, int n) {
        for (int i = 0; i < n; i++) {
            putLong(a[i]);
        }
    }

    public void putBools(boolean[] a, int n) {
        for (int i = 0; i < n; i++) {
            putBool(a[i]);
        }
    }

    public int getByte() {
        if (pos + 1 > limit) {
            underflow = true;
            return 0;
        }
        return buf[pos++];
    }

    public boolean getBool() {
        return getByte() != 0;
    }

    public int getInt() {
        if (pos + 4 > limit) {
            underflow = true;
            return 0;
        }
        int v = (buf[pos] & 0xff) << 24 | (buf[pos + 1] & 0xff) << 16 | (buf[pos + 2] & 0xff) << 8 | (buf[pos + 3] & 0xff);
        pos += 4;
        return v;
    }

    public long getLong() {
        if (pos + 8 > limit) {
            underflow = true;
            return 0;
        }
        long v = 0;
        for (int i = 0; i < 8; i++) {
            v = (v << 8) | (buf[pos++] & 0xffL);
        }
        return v;
    }

    public double getDouble() {
        return Double.longBitsToDouble(getLong());
    }

    /** An enum written by {@link #putEnum}; {@code values} is the caller's cached {@code values()} array. */
    public <E extends Enum<E>> E getEnum(E[] values) {
        int i = getByte();
        return i < 0 || i >= values.length ? null : values[i];
    }

    public <E extends Enum<E>> E getEnum(E[] values, E fallback) {
        E v = getEnum(values);
        return v == null ? fallback : v;
    }

    public void getDoubles(double[] a, int n) {
        for (int i = 0; i < n; i++) {
            a[i] = getDouble();
        }
    }

    public void getInts(int[] a, int n) {
        for (int i = 0; i < n; i++) {
            a[i] = getInt();
        }
    }

    public void getLongs(long[] a, int n) {
        for (int i = 0; i < n; i++) {
            a[i] = getLong();
        }
    }

    public void getBools(boolean[] a, int n) {
        for (int i = 0; i < n; i++) {
            a[i] = getBool();
        }
    }

    /** Reads a count written before a count-prefixed array, clamped to 0 to {@code max}. */
    public int getCount(int max) {
        return clampCount(getInt(), max);
    }

    public static int clampCount(int n, int max) {
        return n < 0 ? 0 : Math.min(n, max);
    }

    /** Reads the {@code n} live entries of a count-prefixed array and zeroes the rest. */
    public void getCounted(double[] a, int n) {
        getDoubles(a, n);
        Arrays.fill(a, n, a.length, 0.0);
    }

    public void getCounted(int[] a, int n) {
        getInts(a, n);
        Arrays.fill(a, n, a.length, 0);
    }

    public void getCounted(long[] a, int n) {
        getLongs(a, n);
        Arrays.fill(a, n, a.length, 0L);
    }
}
