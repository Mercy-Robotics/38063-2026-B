package org.firstinspires.ftc.teamcode.localization;

/** A ring of time-stamped samples with linear interpolation; the subclasses hold the values. Does not allocate. */
abstract class TimeRing {
    /** About 1.5 s of samples at 85 Hz. */
    public static final int CAPACITY = 128;

    final long[] t = new long[CAPACITY];
    int head = -1;
    int size;

    public void clear() {
        head = -1;
        size = 0;
    }

    public int size() {
        return size;
    }

    /** The newest sample time, or {@link Long#MIN_VALUE} when empty. */
    public long newestNs() {
        return size == 0 ? Long.MIN_VALUE : t[head];
    }

    /** The oldest sample time, or {@link Long#MAX_VALUE} when empty. */
    public long oldestNs() {
        return size == 0 ? Long.MAX_VALUE : t[(head - size + 1 + CAPACITY) % CAPACITY];
    }

    /** The time of the sample {@code k} back from the newest (0 = newest). */
    public long timeAt(int k) {
        return t[(head - k + CAPACITY) % CAPACITY];
    }

    /** Moves the head to a new slot at {@code ns}; the oldest sample is overwritten when the ring is full. */
    void advance(long ns) {
        head = (head + 1) % CAPACITY;
        t[head] = ns;
        if (size < CAPACITY) {
            size++;
        }
    }

    /** The index of the newer end of the segment that holds {@code ns}, or -1 outside the ring. */
    int segmentEnd(long ns) {
        if (size == 0 || ns > t[head] || ns < oldestNs()) {
            return -1;
        }
        int i = head;
        for (int k = 1; k < size && t[prev(i)] > ns; k++) {
            i = prev(i);
        }
        return i;
    }

    /** Where {@code ns} sits in the segment that ends at {@code i} (1 at the newer end). */
    double fraction(int i, long ns) {
        long older = t[prev(i)];
        return ns == t[i] ? 1.0 : (double) (ns - older) / (double) (t[i] - older);
    }

    static double lerp(double[] v, int i, double u) {
        double older = v[prev(i)];
        return u == 1.0 ? v[i] : older + (v[i] - older) * u;
    }

    static int prev(int i) {
        return (i - 1 + CAPACITY) % CAPACITY;
    }
}
