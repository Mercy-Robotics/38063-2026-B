package org.firstinspires.ftc.fieldlab;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.concurrent.locks.LockSupport;
import java.util.function.LongSupplier;

/**
 * FL-15's writer (M2-PLAN.md G8): a FieldLab copy of the write and {@code fsync} pattern of Queen Bee's log writer
 * thread (FieldLab cannot compile Queen Bee's code). The OpMode thread copies each record into a byte ring
 * ({@link #offer(long)}, never blocks: a full ring drops the record and counts it); a background thread drains every
 * readable byte in one {@code write}, then flushes and {@code fsync}s once the sync period has passed, and once more on
 * stop. Every pass that wrote is timed (the write call and the sync call) into preallocated arrays, so the card writes
 * its CSV after the timed part.
 * <p>
 * Thread priority one step below normal and a daemon thread, like the log writer. {@link #pump()} runs one pass on the
 * caller's thread (tests).
 */
public final class SdWriterCopy {
    /** Where the bytes go. */
    public interface Sink {
        void write(byte[] b, int off, int n) throws IOException;

        /** Flush and force to the storage device. */
        void sync() throws IOException;

        void close() throws IOException;
    }

    /** {@code FileOutputStream} plus {@code FileDescriptor.sync()}, as the log writer's file sink. */
    public static final class FileSink implements Sink {
        private final FileOutputStream out;

        public FileSink(File file) throws IOException {
            File dir = file.getParentFile();
            if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
                throw new IOException("cannot create folder " + dir);
            }
            out = new FileOutputStream(file);
        }

        @Override
        public void write(byte[] b, int off, int n) throws IOException {
            out.write(b, off, n);
        }

        @Override
        public void sync() throws IOException {
            out.flush();
            out.getFD().sync();
        }

        @Override
        public void close() throws IOException {
            out.close();
        }
    }

    static final long IDLE_PARK_NS = 2_000_000L;

    private final Sink sink;
    private final LongSupplier nanos;
    private final long syncPeriodNs;
    private final int recordBytes;
    private final byte[] ring;
    private final byte[] record;
    private volatile long writePos;
    private volatile long readPos;
    private volatile long offered;
    private volatile long dropped;

    private final long[] passStartNs;
    private final int[] passBytes;
    private final long[] passWriteNs;
    private final long[] passSyncNs;
    private volatile int passes;

    private volatile boolean stopRequested;
    private volatile boolean stopped;
    private volatile boolean failed;
    private volatile String failure = "";
    private long lastSyncNs;
    private boolean dirty;
    private Thread thread;

    /**
     * @param sink where the bytes go
     * @param recordBytes bytes per record (600 or 2,000 in FL-15)
     * @param ringBytes the ring size (a power of two is not required)
     * @param maxPasses timed passes kept (later passes are written but not timed)
     * @param nanos a monotonic nanosecond source
     * @param syncPeriodS flush and fsync period in seconds (1 s in FL-15)
     */
    public SdWriterCopy(Sink sink, int recordBytes, int ringBytes, int maxPasses, LongSupplier nanos,
            double syncPeriodS) {
        this.sink = sink;
        this.nanos = nanos;
        this.syncPeriodNs = (long) (syncPeriodS * 1e9);
        this.recordBytes = recordBytes;
        this.ring = new byte[Math.max(ringBytes, recordBytes)];
        this.record = new byte[recordBytes];
        for (int i = 0; i < recordBytes; i++) {
            record[i] = (byte) ('a' + (i % 26));
        }
        record[recordBytes - 1] = '\n';
        passStartNs = new long[maxPasses];
        passBytes = new int[maxPasses];
        passWriteNs = new long[maxPasses];
        passSyncNs = new long[maxPasses];
        lastSyncNs = nanos.getAsLong();
    }

    /** Starts the background thread (daemon, one step below normal priority). */
    public synchronized void start() {
        if (thread != null) {
            return;
        }
        thread = new Thread(this::runLoop, "FlSdWriter");
        thread.setDaemon(true);
        thread.setPriority(Thread.NORM_PRIORITY - 1);
        thread.start();
    }

    /**
     * OpMode thread: copies one record (its first 8 bytes carry the time) into the ring. False when the ring is full:
     * the record is dropped and counted. Allocation-free.
     */
    public boolean offer(long tNs) {
        offered = offered + 1;
        long w = writePos;
        if (ring.length - (w - readPos) < recordBytes) {
            dropped = dropped + 1;
            return false;
        }
        for (int k = 0; k < 8 && k < recordBytes; k++) {
            record[k] = (byte) ('0' + ((tNs >>> (k * 4)) & 0x0F));
        }
        int at = (int) (w % ring.length);
        int first = Math.min(recordBytes, ring.length - at);
        System.arraycopy(record, 0, ring, at, first);
        if (first < recordBytes) {
            System.arraycopy(record, first, ring, 0, recordBytes - first);
        }
        writePos = w + recordBytes;
        return true;
    }

    /** Asks the thread to drain, sync once more, close, and end. */
    public void requestStop() {
        stopRequested = true;
        Thread t = thread;
        if (t != null) {
            LockSupport.unpark(t);
        }
    }

    /** Waits up to timeoutMs for the thread to end; true when it ended. */
    public boolean awaitStop(long timeoutMs) throws InterruptedException {
        Thread t = thread;
        if (t == null) {
            return stopped;
        }
        t.join(timeoutMs);
        return !t.isAlive();
    }

    /** One pass on the caller's thread; returns the bytes written. */
    public int pump() {
        return pass(stopRequested);
    }

    private int pass(boolean finalPass) {
        long r = readPos;
        long avail = writePos - r;
        int written = 0;
        long start = nanos.getAsLong();
        long writeNs = 0L;
        if (avail > 0) {
            int at = (int) (r % ring.length);
            int first = (int) Math.min(avail, ring.length - at);
            if (!failed) {
                try {
                    sink.write(ring, at, first);
                    if (first < avail) {
                        sink.write(ring, 0, (int) (avail - first));
                    }
                    dirty = true;
                } catch (IOException | RuntimeException e) {
                    fail("write", e);
                }
            }
            writeNs = nanos.getAsLong() - start;
            written = (int) avail;
            readPos = r + avail;
        }
        long syncNs = 0L;
        long now = nanos.getAsLong();
        if (!failed && dirty && (finalPass || now - lastSyncNs >= syncPeriodNs)) {
            try {
                sink.sync();
                syncNs = Math.max(1L, nanos.getAsLong() - now);
                dirty = false;
            } catch (IOException | RuntimeException e) {
                fail("sync", e);
            }
            lastSyncNs = now;
        }
        if (written > 0 || syncNs > 0) {
            int p = passes;
            if (p < passStartNs.length) {
                passStartNs[p] = start;
                passBytes[p] = written;
                passWriteNs[p] = writeNs;
                passSyncNs[p] = syncNs;
                passes = p + 1;
            }
        }
        if (finalPass && !stopped) {
            try {
                sink.close();
            } catch (IOException | RuntimeException e) {
                if (!failed) {
                    fail("close", e);
                }
            }
            stopped = true;
        }
        return written;
    }

    private void runLoop() {
        while (true) {
            boolean last = stopRequested;
            int n = pass(last);
            if (last) {
                return;
            }
            if (n == 0) {
                LockSupport.parkNanos(IDLE_PARK_NS);
            }
        }
    }

    private void fail(String what, Exception e) {
        failed = true;
        failure = what + " failed: " + e.getClass().getSimpleName()
                + (e.getMessage() == null ? "" : " (" + e.getMessage() + ")");
    }

    public boolean failed() {
        return failed;
    }

    public String failure() {
        return failure;
    }

    public boolean stopped() {
        return stopped;
    }

    public long offered() {
        return offered;
    }

    public long dropped() {
        return dropped;
    }

    /** Timed passes so far (rows of the FL-15 file). */
    public int passes() {
        return passes;
    }

    public long passStartNs(int i) {
        return passStartNs[i];
    }

    public int passBytes(int i) {
        return passBytes[i];
    }

    public long passWriteNs(int i) {
        return passWriteNs[i];
    }

    /** The sync time of pass i, 0 when that pass did not sync. */
    public long passSyncNs(int i) {
        return passSyncNs[i];
    }

    public int recordBytes() {
        return recordBytes;
    }
}
