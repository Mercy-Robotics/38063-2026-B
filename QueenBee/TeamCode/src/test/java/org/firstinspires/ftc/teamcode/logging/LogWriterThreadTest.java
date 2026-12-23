package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicLong;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The ring and the writer thread: whole records or nothing, the sync cadence, the QB-AUTO channel, and failing sinks. */
public class LogWriterThreadTest {
    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    /** Counts syncs and can fail on demand. */
    static final class MemorySink implements LogWriterThread.Sink {
        final ByteArrayOutputStream out = new ByteArrayOutputStream();
        int syncs;
        boolean closed;
        boolean failWrites;
        boolean failSyncs;

        @Override
        public void write(byte[] b, int off, int n) throws IOException {
            if (failWrites) {
                throw new IOException("ENOSPC (no space left on device)");
            }
            out.write(b, off, n);
        }

        @Override
        public void sync() throws IOException {
            if (failSyncs) {
                throw new IOException("sync failed");
            }
            syncs++;
        }

        @Override
        public void close() {
            closed = true;
        }
    }

    @Test
    public void ringTakesWholeRecordsOrNothingAndWraps() {
        ByteRing ring = new ByteRing(10);
        byte[] a = {1, 2, 3, 4, 5, 6};
        assertTrue(ring.offer(a, 0, 6));
        assertFalse("does not fit: nothing written", ring.offer(a, 0, 6));
        assertEquals(6, ring.used());
        byte[] dst = new byte[10];
        assertEquals(4, ring.poll(dst, 0, 4));
        assertTrue("wraps around the end", ring.offer(new byte[] {7, 8, 9, 10, 11, 12, 13, 14}, 0, 8));
        assertEquals(10, ring.used());
        assertEquals(10, ring.poll(dst, 0, 10));
        assertArrayEquals(new byte[] {5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, dst);
        assertEquals(0, ring.used());
    }

    @Test
    public void pumpWritesInOrderAndSyncsOnThePeriodAndAtStop() {
        ByteRing ring = new ByteRing(64);
        MemorySink sink = new MemorySink();
        AtomicLong now = new AtomicLong(0);
        LogWriterThread w = new LogWriterThread(ring, sink, null, now::get, 0.25);
        ring.offer(new byte[] {1, 2, 3}, 0, 3);
        w.pump();
        assertEquals(0, sink.syncs);
        now.set(240_000_000L);
        ring.offer(new byte[] {4}, 0, 1);
        w.pump();
        assertEquals("not yet 0.25 s", 0, sink.syncs);
        now.set(250_000_000L);
        w.pump();
        assertEquals(1, sink.syncs);
        now.set(600_000_000L);
        w.pump();
        assertEquals("nothing new: no sync", 1, sink.syncs);
        ring.offer(new byte[] {5}, 0, 1);
        w.requestStop();
        w.pump();
        assertEquals("one more sync at stop", 2, sink.syncs);
        assertTrue(sink.closed);
        assertTrue(w.stopped());
        assertArrayEquals(new byte[] {1, 2, 3, 4, 5}, sink.out.toByteArray());
        assertEquals(5, w.bytesWritten());
    }

    @Test
    public void aFailingWriteTurnsTheLogOffAndStillDrainsTheRing() {
        ByteRing ring = new ByteRing(16);
        MemorySink sink = new MemorySink();
        List<String> lines = new ArrayList<>();
        LogWriterThread w = new LogWriterThread(ring, sink, (tag, text) -> lines.add(tag + " " + text), () -> 0L, 0.25);
        sink.failWrites = true;
        ring.offer(new byte[8], 0, 8);
        w.pump();
        assertTrue(w.failed());
        assertTrue(w.failure().contains("ENOSPC"));
        assertEquals("told once", 1, lines.size());
        assertTrue(lines.get(0), lines.get(0).startsWith("QB-LOG match log off: write failed"));
        assertEquals("the ring is drained so the producer never stalls", 0, ring.used());
        sink.failWrites = false;
        ring.offer(new byte[8], 0, 8);
        w.pump();
        assertEquals("nothing more is written once off", 0, sink.out.size());
    }

    @Test
    public void aFailingSyncTurnsTheLogOff() {
        ByteRing ring = new ByteRing(16);
        MemorySink sink = new MemorySink();
        LogWriterThread w = new LogWriterThread(ring, sink, null, () -> 0L, 0.0);
        sink.failSyncs = true;
        ring.offer(new byte[2], 0, 2);
        w.pump();
        assertTrue(w.failed());
    }

    @Test
    public void qbAutoLinesGoOutOnTheWriterSideAndOverflowIsCounted() {
        ByteRing ring = new ByteRing(16);
        List<String> lines = new ArrayList<>();
        LogWriterThread w = new LogWriterThread(ring, new MemorySink(), (tag, text) -> lines.add(tag + " " + text),
                () -> 0L, 0.25);
        w.qbAuto("ZERO gyro at loop 12");
        w.qbAuto("START heading ok");
        assertTrue("nothing is handed on from the OpMode thread", lines.isEmpty());
        w.pump();
        assertEquals(2, lines.size());
        assertEquals("QB-AUTO ZERO gyro at loop 12", lines.get(0));
        for (int i = 0; i < LogWriterThread.TEXT_QUEUE + 3; i++) {
            w.qbAuto("x");
        }
        assertEquals(3, w.textDropped());
    }

    @Test
    public void theThreadWritesAFileAndEndsAfterStop() throws Exception {
        File f = new File(tmp.getRoot(), "logs/sub/run.wpilog");
        ByteRing ring = new ByteRing(1024);
        LogWriterThread w = new LogWriterThread(ring, new LogWriterThread.FileSink(f), null, System::nanoTime, 0.25);
        w.start();
        WpilogWriter frame = WpilogWriter.growable();
        frame.header("{}");
        frame.start(1, "/Loop/Index", WpilogWriter.TYPE_DOUBLE, "", 0);
        for (int i = 0; i < 10; i++) {
            frame.appendDouble(1, 1000L * i, i);
        }
        assertTrue(ring.offer(frame.buffer(), 0, frame.size()));
        w.requestStop();
        assertTrue(w.awaitStop(5000));
        assertFalse(w.failed());
        WpilogReader.Log log = WpilogReader.read(LogTestFiles.readBytes(f));
        assertEquals(10, log.entry("/Loop/Index").records.size());
    }
}
