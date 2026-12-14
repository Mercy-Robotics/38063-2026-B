package org.firstinspires.ftc.teamcode.logging;

/**
 * The preallocated byte ring between the OpMode thread and {@link LogWriterThread} (ARCHITECTURE.md 15). One producer (the
 * OpMode thread) and one consumer (the writer thread), no lock: each side writes only its own position, published through
 * a {@code volatile} field. {@link #offer} copies a whole record or nothing, so a full ring drops whole records (one loop
 * each) and never blocks the producer. No allocation after construction.
 */
public final class ByteRing {
    private final byte[] buf;
    /** Bytes ever written; written only by the producer. */
    private volatile long writePos;
    /** Bytes ever read; written only by the consumer. */
    private volatile long readPos;

    public ByteRing(int capacityBytes) {
        if (capacityBytes <= 0) {
            throw new IllegalArgumentException("ring capacity must be positive");
        }
        buf = new byte[capacityBytes];
    }

    public int capacity() {
        return buf.length;
    }

    /** Bytes waiting for the consumer. */
    public int used() {
        return (int) (writePos - readPos);
    }

    public int free() {
        return buf.length - used();
    }

    /** Producer: copies {@code src[off, off + n)} into the ring, or nothing when it does not fit. Never blocks. */
    public boolean offer(byte[] src, int off, int n) {
        long w = writePos;
        if (n > buf.length - (int) (w - readPos)) {
            return false;
        }
        int at = (int) (w % buf.length);
        int first = Math.min(n, buf.length - at);
        System.arraycopy(src, off, buf, at, first);
        if (n > first) {
            System.arraycopy(src, off + first, buf, 0, n - first);
        }
        writePos = w + n;
        return true;
    }

    /** Consumer: the readable bytes form at most two spans; this gives the first one's start index in the backing array. */
    public int readIndex() {
        return (int) (readPos % buf.length);
    }

    /** Consumer: the length of the first contiguous readable span (0 when empty). */
    public int readableSpan() {
        int used = used();
        int at = readIndex();
        return Math.min(used, buf.length - at);
    }

    /** Consumer: the backing array (read only {@link #readableSpan()} bytes from {@link #readIndex()}). */
    byte[] array() {
        return buf;
    }

    /** Consumer: marks {@code n} bytes as read. */
    public void advance(int n) {
        readPos = readPos + n;
    }

    /** Consumer: copies up to {@code max} readable bytes into {@code dst} at {@code off}; returns the count. */
    public int poll(byte[] dst, int off, int max) {
        int total = 0;
        while (total < max) {
            int span = Math.min(readableSpan(), max - total);
            if (span <= 0) {
                break;
            }
            System.arraycopy(buf, readIndex(), dst, off + total, span);
            advance(span);
            total += span;
        }
        return total;
    }
}
