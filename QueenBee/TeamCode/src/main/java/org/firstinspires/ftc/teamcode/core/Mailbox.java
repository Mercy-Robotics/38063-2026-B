package org.firstinspires.ftc.teamcode.core;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * A lock-free triple buffer from one writer thread to one reader thread. Each side owns its slot alone, so a read is
 * never torn, and an unread older result is overwritten. The atomic swap is the memory fence; neither side allocates or
 * blocks.
 */
public final class Mailbox<T> {
    public interface Factory<T> {
        T create();
    }

    private static final int INDEX_MASK = 3;
    private static final int FRESH = 4;

    private final Object[] slots = new Object[3];
    private final long[] slotSeq = new long[3];
    /** The middle slot index, plus {@link #FRESH} while the reader has not taken it. */
    private final AtomicInteger middle;

    // Writer side.
    private int back;
    private long writeSeq;
    // Reader side.
    private int front;
    private long readSeq;

    public Mailbox(Factory<T> factory) {
        for (int i = 0; i < 3; i++) {
            slots[i] = factory.create();
        }
        front = 0;
        middle = new AtomicInteger(1);
        back = 2;
    }

    /** Writer: the slot to fill before {@link #publish()}. */
    @SuppressWarnings("unchecked")
    public T writeSlot() {
        return (T) slots[back];
    }

    /** Writer: publishes the filled slot and returns its sequence number (1, 2, ...). */
    public long publish() {
        long seq = ++writeSeq;
        slotSeq[back] = seq;
        back = middle.getAndSet(back | FRESH) & INDEX_MASK;
        return seq;
    }

    /** Reader: takes the newest publish; true when {@link #read()} changed. */
    public boolean poll() {
        if ((middle.get() & FRESH) == 0) {
            return false;
        }
        front = middle.getAndSet(front) & INDEX_MASK;
        readSeq = slotSeq[front];
        return true;
    }

    /** Reader: the slot of the last successful {@link #poll()} (a blank slot before the first). */
    @SuppressWarnings("unchecked")
    public T read() {
        return (T) slots[front];
    }

    /** Reader: the sequence number of {@link #read()}; 0 = nothing taken yet. */
    public long readSeq() {
        return readSeq;
    }
}
