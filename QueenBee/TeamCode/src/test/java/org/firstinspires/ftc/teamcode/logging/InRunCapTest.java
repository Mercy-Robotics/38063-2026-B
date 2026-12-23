package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;
import java.util.concurrent.atomic.AtomicLong;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;

/** A log stops at its byte cap or when the card runs low, with one {@code LOG_OFF} alert; the loop runs on and the file reads. */
public class InRunCapTest {
    static void loops(LogFixtures.MemoryLog m, int from, int to, SplittableRandom rng) {
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        for (int i = from; i < to; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
    }

    @Test
    public void theFileStopsAtItsByteCapWithOneAlert() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        long cap = 40_000;
        m.writer.limit(cap, null, 0);
        long eventsBefore = m.alerts.eventTotal();
        SplittableRandom rng = new SplittableRandom(3);
        loops(m, 0, 2000, rng);
        assertTrue(m.writer.capped());
        assertTrue(m.writer.failed());
        assertTrue(m.log.isOff());
        assertTrue("at most the cap: " + m.bytes.size(), m.bytes.size() <= cap);
        assertTrue("most of the cap was used: " + m.bytes.size(), m.bytes.size() > cap / 2);
        assertEquals(m.bytes.size(), m.writer.bytesWritten());
        assertTrue("the drained bytes are counted", m.writer.bytesDropped() > 0);
        int off = m.alerts.find(InputLog.ALERT_LOG_OFF);
        assertTrue(m.alerts.isActive(off));
        assertTrue(m.alerts.detail(off), m.alerts.detail(off).contains("file cap"));
        assertEquals("exactly one alert event", 1, m.alerts.eventTotal() - eventsBefore);
        byte[] file = m.finish();
        WpilogReader.Log log = WpilogReader.read(file);
        assertTrue("the file reads up to the cap", log.records.size() > 100);
    }

    @Test
    public void lowFreeSpaceStopsTheFileOnTheWriterThread() {
        ByteRing ring = new ByteRing(4096);
        LogWriterThreadTest.MemorySink sink = new LogWriterThreadTest.MemorySink();
        AtomicLong clock = new AtomicLong();
        AtomicLong free = new AtomicLong(1L << 30);
        int[] freeReads = new int[1];
        LogWriterThread w = new LogWriterThread(ring, sink, null, clock::get, 0.25);
        w.limit(Long.MAX_VALUE, () -> {
            freeReads[0]++;
            return free.get();
        }, 64L << 20);
        byte[] chunk = new byte[100];
        assertTrue(ring.offer(chunk, 0, chunk.length));
        w.pump();
        assertEquals("checked before the first write", 1, freeReads[0]);
        assertEquals(100, sink.out.size());
        free.set(10L << 20); // the card fills up
        assertTrue(ring.offer(chunk, 0, chunk.length));
        clock.addAndGet(100_000_000L); // under the period: not checked yet
        w.pump();
        assertEquals(1, freeReads[0]);
        assertEquals(200, sink.out.size());
        assertTrue(ring.offer(chunk, 0, chunk.length));
        clock.addAndGet(200_000_000L); // the period passed
        w.pump();
        assertEquals(2, freeReads[0]);
        assertTrue(w.capped());
        assertTrue(w.failed());
        assertTrue(w.failure(), w.failure().contains("free space"));
        assertEquals("nothing written past the margin", 200, sink.out.size());
        assertEquals(100, w.bytesDropped());
        assertTrue("what was written is synced first", sink.syncs >= 1);
        assertTrue(ring.offer(chunk, 0, chunk.length));
        clock.addAndGet(1_000_000_000L);
        w.pump();
        assertEquals("never read again once stopped", 2, freeReads[0]);
        assertEquals(200, w.bytesDropped());
        assertEquals("no write after the stop", 200, sink.out.size());
    }
}
