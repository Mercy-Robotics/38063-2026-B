package org.firstinspires.ftc.teamcode.core;

/**
 * Exact hub transactions per loop, by kind; the robot and the sim count by the same rules. Diagnostics only.
 * Allocation-free.
 */
public final class TxCounter {
    /** Later transactions are counted but not listed. */
    public static final int LIST_CAPACITY = 64;
    public static final int NO_DEVICE = -1;

    private static final TxKind[] KINDS = TxKind.values();

    private final int[] counts = new int[KINDS.length];
    private final long[] cumulative = new long[KINDS.length];
    private final byte[] listKind = new byte[LIST_CAPACITY];
    private final int[] listDevice = new int[LIST_CAPACITY];
    private int listSize;
    private int total;
    private long loops;

    public void beginLoop() {
        for (int i = 0; i < counts.length; i++) {
            counts[i] = 0;
        }
        listSize = 0;
        total = 0;
        loops++;
    }

    public void add(TxKind kind) {
        add(kind, NO_DEVICE);
    }

    /** Counts one transaction of a kind on a device (the world's own device id). */
    public void add(TxKind kind, int device) {
        int k = kind.ordinal();
        counts[k]++;
        cumulative[k]++;
        total++;
        if (listSize < LIST_CAPACITY) {
            listKind[listSize] = (byte) k;
            listDevice[listSize] = device;
            listSize++;
        }
    }

    /** All kinds, this loop. */
    public int txTotal() {
        return total;
    }

    /** One kind, this loop. */
    public int txOf(TxKind kind) {
        return counts[kind.ordinal()];
    }

    /** One kind, since construction. */
    public long txCumulative(TxKind kind) {
        return cumulative[kind.ordinal()];
    }

    public long txLoops() {
        return loops;
    }

    public int txListSize() {
        return listSize;
    }

    public TxKind txListKind(int i) {
        return KINDS[listKind[i]];
    }

    public int txListDevice(int i) {
        return listDevice[i];
    }
}
