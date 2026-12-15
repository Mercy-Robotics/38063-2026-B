package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;

/** FL-15's copy of the log writer's pattern: one write per pass, fsync on the period and at stop, drops counted. */
public class SdWriterCopyTest {
    private static final class MemorySink implements SdWriterCopy.Sink {
        final ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        int writes;
        int syncs;
        boolean closed;

        @Override
        public void write(byte[] b, int off, int n) {
            bytes.write(b, off, n);
            writes++;
        }

        @Override
        public void sync() {
            syncs++;
        }

        @Override
        public void close() {
            closed = true;
        }
    }

    private long now;

    @Test
    public void passesWriteEverythingAndSyncOnThePeriod() {
        MemorySink sink = new MemorySink();
        SdWriterCopy w = new SdWriterCopy(sink, 600, 600 * 10, 100, () -> now, 1.0);
        for (int i = 0; i < 3; i++) {
            assertTrue(w.offer(now));
        }
        now += 100_000_000L;
        assertEquals(1800, w.pump());
        assertEquals(0L, w.passSyncNs(0)); // under the 1 s period
        now += 1_000_000_000L;
        w.offer(now);
        assertEquals(600, w.pump());
        assertTrue(w.passSyncNs(1) > 0L);
        assertEquals(1, sink.syncs);
        w.offer(now);
        w.requestStop();
        w.pump();
        assertTrue(w.stopped());
        assertTrue(sink.closed);
        assertEquals(2, sink.syncs); // the final pass syncs
        assertEquals(3, w.passes());
        assertEquals(5 * 600, sink.bytes.size());
        assertEquals(5, w.offered());
        assertEquals(0, w.dropped());
        assertFalse(w.failed());
    }

    @Test
    public void aFullRingDropsAndCounts() {
        MemorySink sink = new MemorySink();
        SdWriterCopy w = new SdWriterCopy(sink, 2000, 4000, 10, () -> now, 1.0);
        assertTrue(w.offer(0));
        assertTrue(w.offer(1));
        assertFalse(w.offer(2));
        assertEquals(1, w.dropped());
        w.pump();
        assertTrue(w.offer(3)); // room again, the ring wraps
        assertTrue(w.offer(4));
        w.pump();
        assertEquals(4 * 2000, sink.bytes.size());
    }

    @Test
    public void aFailingSinkIsReportedNotThrown() {
        SdWriterCopy.Sink bad = new SdWriterCopy.Sink() {
            @Override
            public void write(byte[] b, int off, int n) throws IOException {
                throw new IOException("disk gone");
            }

            @Override
            public void sync() {
            }

            @Override
            public void close() {
            }
        };
        SdWriterCopy w = new SdWriterCopy(bad, 600, 6000, 10, () -> now, 1.0);
        w.offer(0);
        w.pump();
        assertTrue(w.failed());
        assertTrue(w.failure().contains("disk gone"));
    }
}
