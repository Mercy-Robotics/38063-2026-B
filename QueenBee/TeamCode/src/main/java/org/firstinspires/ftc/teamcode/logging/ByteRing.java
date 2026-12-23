package org.firstinspires.ftc.teamcode.logging;

/**
 * The byte ring between the OpMode thread (the one producer) and {@link LogWriterThread} (the one consumer). No lock: each
 * side writes only its own position. No allocation after construction.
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

    /** Bytes waiting for the consumer. */
    public int used() {
        return (int) (writePos - readPos);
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

    /** Consumer: the index of the first readable byte in {@link #array()}. */
    public int readIndex() {
        return (int) (readPos % buf.length);
    }

    /** Consumer: the length of the first contiguous readable span (0 when empty). */
    public int readableSpan() {
        int used = used();
        int at = readIndex();
        return Math.min(used, buf.length - at);
    }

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
