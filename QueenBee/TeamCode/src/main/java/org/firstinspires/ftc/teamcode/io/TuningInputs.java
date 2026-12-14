package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The {@code TuningShadow} changes this loop (ARCHITECTURE.md 13, 15): count, slot index, new value as raw bits. Replay
 * applies them at their logged loop. More than {@link #CAPACITY} changes in one loop carry over to the next ({@code pending}).
 */
public final class TuningInputs {
    public static final int CAPACITY = 32;

    /** Changes this loop (0 to CAPACITY). */
    public int count;
    /** Per change: the TuningShadow slot. */
    public final int[] slot = new int[32];
    /** Per change: the new value (double raw bits, an int or long value, or 0 and 1 for a boolean). */
    public final long[] bits = new long[32];
    /** More changes wait for the next loop. */
    public boolean pending;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putInt(count);
        r.putInts(slot, clampCount(count, 32));
        r.putLongs(bits, clampCount(count, 32));
        r.putBool(pending);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        count = r.getCount(CAPACITY);
        readCounted(r, slot, clampCount(count, 32));
        readCounted(r, bits, clampCount(count, 32));
        pending = r.getBool();
    }

    private static int clampCount(int n, int max) {
        return n < 0 ? 0 : Math.min(n, max);
    }

    /** Reads {@code n} live entries and zeroes the rest (a count-prefixed array). */
    private static void readCounted(LogRecord r, int[] a, int n) {
        r.getInts(a, n);
        for (int i = n; i < a.length; i++) {
            a[i] = 0;
        }
    }

    /** Reads {@code n} live entries and zeroes the rest (a count-prefixed array). */
    private static void readCounted(LogRecord r, long[] a, int n) {
        r.getLongs(a, n);
        for (int i = n; i < a.length; i++) {
            a[i] = 0;
        }
    }
}
