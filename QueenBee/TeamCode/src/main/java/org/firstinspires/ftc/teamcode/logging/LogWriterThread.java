package org.firstinspires.ftc.teamcode.logging;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.concurrent.locks.LockSupport;
import java.util.function.LongSupplier;

/**
 * The only file I/O of the input log (ARCHITECTURE.md 5.2 and 15, M1-PLAN.md 6.1). It drains the {@link ByteRing} the
 * OpMode thread fills, writes the bytes to the {@link Sink}, and flushes plus {@code fsync}s every
 * {@link #DEFAULT_SYNC_PERIOD_S} and once more after {@link #requestStop()} (championship A7), so a power cut loses at most
 * that much. The OpMode thread never writes, flushes, or syncs a file.
 * <p>
 * A write or sync that throws disables the log: {@link #failed()} turns true, nothing more is written, and the ring is
 * still drained (and discarded) so the producer never sees a full ring forever. {@link InputLog} raises the one alert.
 * <p>
 * The {@code QB-AUTO} text channel (ARCHITECTURE.md 15, LOCALIZATION.md 6.6.8): short lines queued by the OpMode thread
 * with {@link #qbAuto(String)} and handed to a {@link TextChannel} from this thread (the Robot Controller log on the
 * robot, through an adapter outside this pure package). M1 provides the channel; its events come in M3.
 * <p>
 * Time comes from an injected source (diagnostics only: the sync period), never from a wall clock call in this package.
 * {@link #pump()} runs one pass on the caller's thread, for the sim, golden-log generation, and tests.
 * <p>
 * {@link #housekeeping(Runnable)} runs once on this thread before the first write: the hub log folder's disk cap
 * ({@link LogFolder}), so deleting old logs never costs the OpMode thread anything.
 * <p>
 * <b>In-run bound</b> ({@link #limit}): a file stops growing at its byte cap, or when the storage's usable space falls
 * under a margin (checked on this thread before the first write and at every sync period). Past either, the bytes
 * written so far are synced, nothing more is written, the rest is drained and counted ({@link #bytesDropped()}), and
 * {@link #failed()} turns true with the reason, so {@link InputLog} raises its one {@code LOG_OFF} alert. The file stays
 * readable: it ends at a whole drained span, at worst inside one frame, like a power cut.
 */
public final class LogWriterThread {
    /** Flush and fsync period [TUNE 0.25 to 0.5 s] (ARCHITECTURE.md 15). */
    public static final double DEFAULT_SYNC_PERIOD_S = 0.25;

    /** Idle wait between passes when the ring is empty [est]. */
    static final long IDLE_PARK_NS = 2_000_000L;

    /** QB-AUTO lines held between passes (about 15 per match are expected; extra lines are dropped and counted). */
    public static final int TEXT_QUEUE = 64;

    /** The Robot Controller log tag of the QB-AUTO channel. */
    public static final String QB_AUTO_TAG = "QB-AUTO";

    /** Where the bytes go: a file on the robot, memory in tests. */
    public interface Sink {
        void write(byte[] b, int off, int n) throws IOException;

        /** Flush and force to the storage device. */
        void sync() throws IOException;

        void close() throws IOException;
    }

    /** Where QB-AUTO lines go (the Robot Controller log on the robot). Called only from the writer thread. */
    public interface TextChannel {
        void line(String tag, String text);
    }

    /** A file sink: {@code FileOutputStream} plus {@code FileDescriptor.sync()}. */
    public static final class FileSink implements Sink {
        private final FileOutputStream out;

        public FileSink(File file) throws IOException {
            File dir = file.getParentFile();
            if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
                throw new IOException("cannot create log folder " + dir);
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

    /** The robot's log folder (ARCHITECTURE.md 15). */
    public static final String ROBOT_LOG_DIR = "/sdcard/FIRST/queenbee/logs";

    private final ByteRing ring;
    private final Sink sink;
    private final TextChannel text;
    private final LongSupplier nanos;
    private final long syncPeriodNs;

    private final String[] textQueue = new String[TEXT_QUEUE];
    private volatile long textWrite;
    private volatile long textRead;
    private volatile long textDropped;

    private volatile boolean stopRequested;
    private volatile boolean stopped;
    private volatile boolean failed;
    private volatile String failure = "";
    private volatile long bytesWritten;
    private volatile long syncs;
    private volatile long maxSyncNs;
    private long lastSyncNs;
    private boolean dirty;
    private Thread thread;
    private volatile Runnable housekeeping;
    private volatile boolean housekeepingFailed;
    private long capBytes = Long.MAX_VALUE;
    private LongSupplier usableBytes;
    private long minFreeBytes;
    private boolean spaceChecked;
    private long lastSpaceCheckNs;
    private volatile boolean capped;
    private volatile long bytesDropped;

    /**
     * @param ring the ring the OpMode thread fills
     * @param sink where the bytes go
     * @param text where QB-AUTO lines go (null: dropped)
     * @param nanos a monotonic nanosecond source (the sync period only)
     * @param syncPeriodS flush and fsync period in seconds
     */
    public LogWriterThread(ByteRing ring, Sink sink, TextChannel text, LongSupplier nanos, double syncPeriodS) {
        this.ring = ring;
        this.sink = sink;
        this.text = text;
        this.nanos = nanos;
        this.syncPeriodNs = (long) (syncPeriodS * 1e9);
        this.lastSyncNs = nanos.getAsLong();
    }

    /**
     * A task run once on the writer thread at the start of its first pass, before any byte is written (INIT, before
     * {@link #start()}): the folder's disk cap. A task that throws is counted ({@link #housekeepingFailed()}) and never
     * stops the log.
     */
    public void housekeeping(Runnable task) {
        housekeeping = task;
    }

    /**
     * The in-run bound (INIT, before {@link #start()}): at most {@code capBytes} in this file, and no write while
     * {@code usableBytes} (the storage's usable space, read on this thread; null: never checked) is under
     * {@code minFreeBytes}.
     */
    public void limit(long capBytes, LongSupplier usableBytes, long minFreeBytes) {
        this.capBytes = capBytes;
        this.usableBytes = usableBytes;
        this.minFreeBytes = minFreeBytes;
    }

    /** True when the byte cap or the free-space margin stopped this file (then {@link #failed()} is true too). */
    public boolean capped() {
        return capped;
    }

    /** Bytes drained without being written since the log stopped writing (a failure or the in-run bound). */
    public long bytesDropped() {
        return bytesDropped;
    }

    /** True when the housekeeping task threw. */
    public boolean housekeepingFailed() {
        return housekeepingFailed;
    }

    /** Starts the background thread (daemon, one step below normal priority, never a background group). */
    public synchronized void start() {
        if (thread != null) {
            return;
        }
        thread = new Thread(this::runLoop, "QbLogWriter");
        thread.setDaemon(true);
        thread.setPriority(Thread.NORM_PRIORITY - 1);
        thread.start();
    }

    /** Asks the thread to drain, sync once more, close, and end. Never blocks the caller. */
    public void requestStop() {
        stopRequested = true;
        Thread t = thread;
        if (t != null) {
            LockSupport.unpark(t);
        }
    }

    /** Waits up to {@code timeoutMs} for the thread to end (tests and the OpMode's final stop). True when it ended. */
    public boolean awaitStop(long timeoutMs) throws InterruptedException {
        Thread t = thread;
        if (t == null) {
            return stopped;
        }
        t.join(timeoutMs);
        return !t.isAlive();
    }

    /**
     * OpMode thread: queues one QB-AUTO line (the reference is stored; build the text outside a hot path). Dropped and
     * counted when the queue is full.
     */
    public void qbAuto(String line) {
        long w = textWrite;
        if (w - textRead >= TEXT_QUEUE) {
            textDropped = textDropped + 1;
            return;
        }
        textQueue[(int) (w % TEXT_QUEUE)] = line;
        textWrite = w + 1;
    }

    /**
     * One pass: drains the ring into the sink, hands queued text lines on, syncs when the period has passed (or when
     * {@code finalPass}), and closes the sink on the final pass. Returns the bytes written. Runs on the writer thread, or
     * on the caller's thread when no thread was started.
     */
    public int pump() {
        return pass(stopRequested);
    }

    private int pass(boolean finalPass) {
        Runnable task = housekeeping;
        if (task != null) {
            housekeeping = null;
            try {
                task.run();
            } catch (RuntimeException e) {
                housekeepingFailed = true; // the cap is housekeeping: a failure never stops the log
            }
        }
        int written = 0;
        long dropped = 0;
        if (!failed && usableBytes != null) {
            long t = nanos.getAsLong();
            if (!spaceChecked || t - lastSpaceCheckNs >= syncPeriodNs) {
                spaceChecked = true;
                lastSpaceCheckNs = t;
                long free;
                try {
                    free = usableBytes.getAsLong();
                } catch (RuntimeException e) {
                    free = Long.MAX_VALUE; // an unreadable free space is not a full card
                }
                if (free < minFreeBytes) {
                    stopWriting("free space under " + (minFreeBytes >> 20) + " MB");
                }
            }
        }
        while (true) {
            int span = ring.readableSpan();
            if (span <= 0) {
                break;
            }
            if (!failed && bytesWritten + written + span > capBytes) {
                stopWriting("file cap " + (capBytes >> 20) + " MB reached");
            }
            if (failed) {
                dropped += span;
            } else {
                try {
                    sink.write(ring.array(), ring.readIndex(), span);
                    dirty = true;
                    written += span;
                } catch (IOException | RuntimeException e) {
                    fail("write", e);
                    dropped += span;
                }
            }
            ring.advance(span);
        }
        bytesWritten = bytesWritten + written;
        if (dropped > 0) {
            bytesDropped = bytesDropped + dropped;
        }
        while (textRead < textWrite) {
            int at = (int) (textRead % TEXT_QUEUE);
            String line = textQueue[at];
            textQueue[at] = null;
            textRead = textRead + 1;
            if (text != null && line != null) {
                try {
                    text.line(QB_AUTO_TAG, line);
                } catch (RuntimeException e) {
                    // The text channel is a copy for people; a failure there never stops the log.
                }
            }
        }
        long now = nanos.getAsLong();
        if (!failed && dirty && (finalPass || now - lastSyncNs >= syncPeriodNs)) {
            try {
                sink.sync();
                long took = nanos.getAsLong() - now;
                if (took > maxSyncNs) {
                    maxSyncNs = took;
                }
                syncs = syncs + 1;
                dirty = false;
            } catch (IOException | RuntimeException e) {
                fail("sync", e);
            }
            lastSyncNs = now;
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

    /** The in-run bound: sync what was written, then write nothing more (the one alert says why). */
    private void stopWriting(String why) {
        if (dirty) {
            try {
                sink.sync();
                syncs = syncs + 1;
                dirty = false;
            } catch (IOException | RuntimeException e) {
                fail("sync", e);
                return;
            }
        }
        capped = true;
        failure = why;
        failed = true;
    }

    private void fail(String what, Exception e) {
        failed = true;
        failure = what + " failed: " + e.getClass().getSimpleName()
                + (e.getMessage() == null ? "" : " (" + e.getMessage() + ")");
    }

    /**
     * True once a write, sync, or close threw, or the in-run bound stopped the file ({@link #capped()}); the log is then
     * off for the rest of the OpMode.
     */
    public boolean failed() {
        return failed;
    }

    /** What failed, for the one alert (empty while healthy). */
    public String failure() {
        return failure;
    }

    public boolean stopped() {
        return stopped;
    }

    public long bytesWritten() {
        return bytesWritten;
    }

    public long syncs() {
        return syncs;
    }

    /** The longest sync so far in ns (diagnostics; FieldLab's SD-stall card measures the same). */
    public long maxSyncNs() {
        return maxSyncNs;
    }

    public long textDropped() {
        return textDropped;
    }
}
