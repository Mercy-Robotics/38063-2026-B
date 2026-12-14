package org.firstinspires.ftc.teamcode.core;

/**
 * Exact hub transactions per loop, by kind (ARCHITECTURE.md 5.4). Every hardware and sim IO, and the shared IO policies
 * ({@code io/OutputCache}, {@code io/SlowWriteQueue}), call {@link #add} once per transaction, so the robot and the sim
 * count by the same rules ({@code TxBudgetTest}). It also keeps this loop's ordered list (kind and device id) for the
 * overrun record and the sim's timing plan.
 * <p>
 * Diagnostics only: the readers ({@code tx...} methods) are used only by {@code Robot}, {@code telemetry},
 * {@code logging}, {@link LoopTimer}, and tests (ArchitectureTest {@code diagnosticsReaders}, G24). Allocation-free.
 */
public final class TxCounter {
    /** Transactions kept in this loop's ordered list; later ones are counted but not listed. */
    public static final int LIST_CAPACITY = 64;
    /** Device id for a transaction with no particular device. */
    public static final int NO_DEVICE = -1;

    private static final TxKind[] KINDS = TxKind.values();

    private final int[] counts = new int[KINDS.length];
    private final long[] cumulative = new long[KINDS.length];
    private final byte[] listKind = new byte[LIST_CAPACITY];
    private final int[] listDevice = new int[LIST_CAPACITY];
    private int listSize;
    private int total;
    private long loops;

    /** Starts a new loop: this loop's counts and list are cleared (cumulative totals stay). */
    public void beginLoop() {
        for (int i = 0; i < counts.length; i++) {
            counts[i] = 0;
        }
        listSize = 0;
        total = 0;
        loops++;
    }

    /** Counts one transaction of a kind with no particular device. */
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

    // ------------------------------------------------------------------------------------------------ readers

    /** Transactions this loop, every kind. */
    public int txTotal() {
        return total;
    }

    /** Transactions of one kind this loop. */
    public int txOf(TxKind kind) {
        return counts[kind.ordinal()];
    }

    /** Transactions of one kind since construction. */
    public long txCumulative(TxKind kind) {
        return cumulative[kind.ordinal()];
    }

    /** Loops begun since construction. */
    public long txLoops() {
        return loops;
    }

    /** Entries in this loop's ordered list (at most {@link #LIST_CAPACITY}). */
    public int txListSize() {
        return listSize;
    }

    /** Kind of list entry {@code i}. */
    public TxKind txListKind(int i) {
        return KINDS[listKind[i]];
    }

    /** Device id of list entry {@code i}. */
    public int txListDevice(int i) {
        return listDevice[i];
    }
}
