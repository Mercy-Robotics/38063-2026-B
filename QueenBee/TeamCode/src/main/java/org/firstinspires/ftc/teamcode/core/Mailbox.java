package org.firstinspires.ftc.teamcode.core;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * A lock-free triple buffer from one writer thread to one reader thread (ARCHITECTURE.md 5.2, SHOT-PHYSICS.md 13; M4
 * plan G3). The three slots are made once by the factory; the writer fills {@link #writeSlot()} and publishes it with a
 * new sequence number, the reader takes the newest published slot with {@link #poll()} and keeps it until its next
 * poll. Each side owns its slot alone, so a read is never torn; the newest result is never lost (an older unread one is
 * overwritten, which is the point: the loop wants the newest); the reader's sequence never goes backward.
 * <p>
 * Neither side allocates or blocks: a publish and a poll are one atomic swap each. The swap is the memory fence (every
 * write into a slot before {@link #publish()} is seen by the reader after the {@link #poll()} that takes the slot).
 * Exactly one writer thread and one reader thread; the sim and replay may use one thread for both.
 *
 * @param <T> the slot type (mutable, preallocated; never handed to a third thread)
 */
public final class Mailbox<T> {
    /** Makes one slot (called 3 times, at construction). */
    public interface Factory<T> {
        T create();
    }

    private static final int INDEX_MASK = 3;
    private static final int FRESH = 4;

    private final Object[] slots = new Object[3];
    /** Sequence number stamped on each slot at publish (written by the writer before the swap). */
    private final long[] slotSeq = new long[3];
    /** The middle slot index, plus {@link #FRESH} when it holds a publish the reader has not taken. */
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

    /** Writer: the slot to fill before {@link #publish()} (the same object until the next publish). */
    @SuppressWarnings("unchecked")
    public T writeSlot() {
        return (T) slots[back];
    }

    /** Writer: publishes the filled slot with the next sequence number (1, 2, ...) and returns it. */
    public long publish() {
        long seq = ++writeSeq;
        slotSeq[back] = seq;
        back = middle.getAndSet(back | FRESH) & INDEX_MASK;
        return seq;
    }

    /** Writer: the last sequence number published (0 = none). */
    public long publishedSeq() {
        return writeSeq;
    }

    /** Reader: takes the newest publish if there is one not yet taken; true when {@link #read()} changed. */
    public boolean poll() {
        if ((middle.get() & FRESH) == 0) {
            return false;
        }
        front = middle.getAndSet(front) & INDEX_MASK;
        readSeq = slotSeq[front];
        return true;
    }

    /** Reader: the slot taken by the last successful {@link #poll()} (a blank slot before the first). */
    @SuppressWarnings("unchecked")
    public T read() {
        return (T) slots[front];
    }

    /** Reader: the sequence number of {@link #read()} (0 = nothing taken yet). */
    public long readSeq() {
        return readSeq;
    }
}
