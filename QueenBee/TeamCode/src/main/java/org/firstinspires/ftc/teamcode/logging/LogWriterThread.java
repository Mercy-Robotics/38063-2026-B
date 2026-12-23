package org.firstinspires.ftc.teamcode.logging;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.concurrent.locks.LockSupport;
import java.util.function.LongSupplier;

/**
 * The only file I/O of the input log: drains the {@link ByteRing} into the {@link Sink} and forces it to the storage
 * device every sync period and once more after {@link #requestStop()}, so a power cut loses at most one period. The
 * OpMode thread never touches a file.
 * <p>
 * A write or sync that throws, the byte cap, or low free space ({@link #limit}) turns {@link #failed()} true: nothing
 * more is written, and the ring is still drained and discarded so the producer never sees it full forever. The file
 * stays readable up to there.
 */
public final class LogWriterThread {
    public static final double DEFAULT_SYNC_PERIOD_S = 0.25;

    static final long IDLE_PARK_NS = 2_000_000L;

    /** QB-AUTO lines held between passes; more are dropped and counted. */
    public static final int TEXT_QUEUE = 64;

    public static final String QB_AUTO_TAG = "QB-AUTO";
    /** This writer's own errors. */
    public static final String LOG_TAG = "QB-LOG";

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
     * @param text where QB-AUTO lines and this writer's own errors go (null: dropped)
     * @param nanos a monotonic nanosecond source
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
     * A task run once on the writer thread before the first write (INIT, before {@link #start()}). A task that throws never
     * stops the log.
     */
    public void housekeeping(Runnable task) {
        housekeeping = task;
    }

    /**
     * Bounds this file (INIT, before {@link #start()}): at most {@code capBytes}, and no write while {@code usableBytes} (the
     * storage's usable space; null: never checked) is under {@code minFreeBytes}.
     */
    public void limit(long capBytes, LongSupplier usableBytes, long minFreeBytes) {
        this.capBytes = capBytes;
        this.usableBytes = usableBytes;
        this.minFreeBytes = minFreeBytes;
    }

    /** True when the byte cap or the free-space margin stopped this file. */
    public boolean capped() {
        return capped;
    }

    /** Bytes drained without being written since the log stopped writing. */
    public long bytesDropped() {
        return bytesDropped;
    }

    public boolean housekeepingFailed() {
        return housekeepingFailed;
    }

    /** Starts the daemon thread, one step below normal priority. */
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

    /** Waits up to {@code timeoutMs} for the thread to end. True when it ended. */
    public boolean awaitStop(long timeoutMs) throws InterruptedException {
        Thread t = thread;
        if (t == null) {
            return stopped;
        }
        t.join(timeoutMs);
        return !t.isAlive();
    }

    /** OpMode thread: queues one QB-AUTO line. */
    public void qbAuto(String line) {
        long w = textWrite;
        if (w - textRead >= TEXT_QUEUE) {
            textDropped = textDropped + 1;
            return;
        }
        textQueue[(int) (w % TEXT_QUEUE)] = line;
        textWrite = w + 1;
    }

    /** One pass on the caller's thread (sim and tests, with no thread started). Returns the bytes written. */
    public int pump() {
        return pass(stopRequested);
    }

    private int pass(boolean finalPass) {
        runHousekeeping();
        checkFreeSpace();
        int written = drainRing();
        handOnText();
        long now = nanos.getAsLong();
        if (!failed && dirty && (finalPass || now - lastSyncNs >= syncPeriodNs)) {
            sync();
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

    private void runHousekeeping() {
        Runnable task = housekeeping;
        if (task == null) {
            return;
        }
        housekeeping = null;
        try {
            task.run();
        } catch (RuntimeException e) {
            housekeepingFailed = true;
            say(LOG_TAG, "pruning old logs failed: " + e);
        }
    }

    /** Before the first write and at every sync period. */
    private void checkFreeSpace() {
        if (failed || usableBytes == null) {
            return;
        }
        long t = nanos.getAsLong();
        if (spaceChecked && t - lastSpaceCheckNs < syncPeriodNs) {
            return;
        }
        spaceChecked = true;
        lastSpaceCheckNs = t;
        long free;
        try {
            free = usableBytes.getAsLong();
        } catch (RuntimeException e) {
            return; // an unreadable free space is not a full card
        }
        if (free < minFreeBytes) {
            stopWriting("free space under " + (minFreeBytes >> 20) + " MB");
        }
    }

    private int drainRing() {
        int written = 0;
        long dropped = 0;
        for (int span = ring.readableSpan(); span > 0; span = ring.readableSpan()) {
            if (!failed && bytesWritten + written + span > capBytes) {
                stopWriting("file cap " + (capBytes >> 20) + " MB reached");
            }
            if (!failed) {
                try {
                    sink.write(ring.array(), ring.readIndex(), span);
                    dirty = true;
                    written += span;
                } catch (IOException | RuntimeException e) {
                    fail("write", e);
                    dropped += span;
                }
            } else {
                dropped += span;
            }
            ring.advance(span);
        }
        bytesWritten += written;
        bytesDropped += dropped;
        return written;
    }

    private void handOnText() {
        while (textRead < textWrite) {
            int at = (int) (textRead % TEXT_QUEUE);
            String line = textQueue[at];
            textQueue[at] = null;
            textRead = textRead + 1;
            if (line != null) {
                say(QB_AUTO_TAG, line);
            }
        }
    }

    private void say(String tag, String line) {
        if (text == null) {
            return;
        }
        try {
            text.line(tag, line);
        } catch (RuntimeException e) {
            // The text channel is a copy for people; a failure there never stops the log.
        }
    }

    private void sync() {
        try {
            sink.sync();
            dirty = false;
        } catch (IOException | RuntimeException e) {
            fail("sync", e);
        }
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

    private void stopWriting(String why) {
        if (dirty) {
            sync();
            if (failed) {
                return;
            }
        }
        capped = true;
        failure = why;
        failed = true;
        say(LOG_TAG, "match log stopped: " + why);
    }

    private void fail(String what, Exception e) {
        failed = true;
        failure = what + " failed: " + e.getClass().getSimpleName()
                + (e.getMessage() == null ? "" : " (" + e.getMessage() + ")");
        say(LOG_TAG, "match log off: " + failure);
    }

    /** True once a write, sync, or close threw, or the file reached a bound; the log is then off. */
    public boolean failed() {
        return failed;
    }

    /** What failed, for the alert (empty while healthy). */
    public String failure() {
        return failure;
    }

    public boolean stopped() {
        return stopped;
    }

    public long bytesWritten() {
        return bytesWritten;
    }

    public long textDropped() {
        return textDropped;
    }
}
