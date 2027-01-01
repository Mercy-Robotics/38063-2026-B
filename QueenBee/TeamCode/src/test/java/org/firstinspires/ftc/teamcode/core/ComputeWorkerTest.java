package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import org.firstinspires.ftc.teamcode.core.ComputeWorker.Outcome;
import org.firstinspires.ftc.teamcode.core.ComputeWorker.Priority;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Assume;
import org.junit.Test;

public class ComputeWorkerTest {
    /** A job of {@code rows} chunks; each writes one deterministic row and logs its name. */
    static final class RowJob implements ComputeWorker.Job {
        final String name;
        final long[] out;
        final List<String> log;
        volatile int next;

        RowJob(String name, int rows, List<String> log) {
            this.name = name;
            this.out = new long[rows];
            this.log = log;
        }

        @Override
        public boolean runChunk() {
            if (next >= out.length) {
                return true;
            }
            long h = 1469598103934665603L ^ next;
            for (int k = 0; k < 2000; k++) {
                h = (h ^ k) * 1099511628211L;
            }
            out[next] = h;
            if (log != null) {
                synchronized (log) {
                    log.add(name + next);
                }
            }
            next++;
            return next >= out.length;
        }
    }

    @Test
    public void aPlanRunsBetweenTheRebuildsChunks() {
        TestClock clock = new TestClock();
        ComputeWorker w = ComputeWorker.inline(clock);
        List<String> log = new ArrayList<>();
        RowJob rebuild = new RowJob("r", 5, log);
        w.post(Priority.REBUILD, rebuild, 0);
        assertEquals(2, w.runInline(2));
        RowJob plan = new RowJob("p", 2, log);
        w.post(Priority.PLAN, plan, 0);
        w.runInline(100);
        assertEquals(Arrays.asList("r0", "r1", "p0", "p1", "r2", "r3", "r4"), log);
        assertEquals(1, w.finished(Priority.PLAN));
        assertEquals(1, w.finished(Priority.REBUILD));
        assertEquals(Outcome.DONE, w.lastOutcome(Priority.REBUILD));
        assertFalse(w.busy());
    }

    @Test
    public void cancelStopsBetweenChunksAndARepostResumes() {
        ComputeWorker w = ComputeWorker.inline(new TestClock());
        List<String> log = new ArrayList<>();
        RowJob rebuild = new RowJob("r", 6, log);
        w.post(Priority.REBUILD, rebuild, 0);
        w.runInline(3);
        w.cancel(Priority.REBUILD);
        assertFalse(w.pending(Priority.REBUILD));
        assertEquals(0, w.runInline(10));
        assertEquals(3, rebuild.next);
        assertEquals(Outcome.CANCELLED, w.lastOutcome(Priority.REBUILD));
        assertEquals(1, w.cancelledCount(Priority.REBUILD));
        w.post(Priority.REBUILD, rebuild, 0);
        w.runInline(10);
        assertEquals(Arrays.asList("r0", "r1", "r2", "r3", "r4", "r5"), log);
        assertEquals(Outcome.DONE, w.lastOutcome(Priority.REBUILD));
    }

    @Test
    public void aJobOverItsTimeLimitIsAbandonedAndReported() {
        TestClock clock = new TestClock();
        ComputeWorker w = ComputeWorker.inline(clock);
        RowJob plan = new RowJob("p", 10, null);
        w.post(Priority.PLAN, plan, 150_000_000L);
        w.runInline(2);
        clock.nanos += 200_000_000L;
        w.runInline(10);
        assertEquals(2, plan.next);
        assertEquals(1, w.overTimeCount(Priority.PLAN));
        assertEquals(Outcome.OVER_TIME, w.lastOutcome(Priority.PLAN));
        assertFalse(w.pending(Priority.PLAN));
    }

    @Test
    public void aThrownJobReportsTheThrowAndTheWorkerGoesOn() {
        ComputeWorker w = ComputeWorker.inline(new TestClock());
        w.post(Priority.PLAN, () -> {
            throw new IllegalStateException("bad plan");
        }, 0);
        RowJob rebuild = new RowJob("r", 2, null);
        w.post(Priority.REBUILD, rebuild, 0);
        w.runInline(10);
        assertEquals(1, w.threwCount(Priority.PLAN));
        assertEquals(Outcome.THREW, w.lastOutcome(Priority.PLAN));
        assertNotNull(w.lastThrow());
        assertTrue(w.lastThrow(), w.lastThrow().contains("bad plan"));
        assertEquals(Outcome.DONE, w.lastOutcome(Priority.REBUILD));
    }

    @Test
    public void inlineAndThreadGiveTheSameBytes() throws Exception {
        RowJob a = new RowJob("a", 40, null);
        ComputeWorker inline = ComputeWorker.inline(new TestClock());
        inline.post(Priority.REBUILD, a, 0);
        inline.runInline(1000);

        RowJob b = new RowJob("b", 40, null);
        ComputeWorker threaded = ComputeWorker.threaded(new TestClock());
        threaded.start();
        try {
            threaded.post(Priority.REBUILD, b, 0);
            for (int i = 0; i < 10_000 && threaded.pending(Priority.REBUILD); i++) {
                Thread.sleep(1);
            }
        } finally {
            threaded.stop(2000);
        }
        assertFalse(threaded.pending(Priority.REBUILD));
        assertEquals(Outcome.DONE, threaded.lastOutcome(Priority.REBUILD));
        assertArrayEquals(a.out, b.out);
    }

    @Test
    public void theThreadCancelsBetweenChunksToo() throws Exception {
        ComputeWorker w = ComputeWorker.threaded(new TestClock());
        RowJob slow = new RowJob("s", 1_000_000, null);
        w.start();
        try {
            w.post(Priority.REBUILD, slow, 0);
            for (int i = 0; i < 10_000 && slow.next < 3; i++) {
                Thread.sleep(1);
            }
            w.cancel(Priority.REBUILD);
            Thread.sleep(20);
            int at = slow.next;
            Thread.sleep(50);
            assertEquals("no chunk after the cancel (one in progress may finish)", at, slow.next);
            assertTrue(slow.next < slow.out.length);
        } finally {
            w.stop(2000);
        }
    }

    @Test
    public void loopSideCallsAllocateNothing() {
        final ComputeWorker w = ComputeWorker.inline(new TestClock());
        final RowJob job = new RowJob("r", 1, null);
        AllocMeter meter = AllocMeter.create();
        Assume.assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        Runnable loop = () -> {
            for (int i = 0; i < 1000; i++) {
                w.post(Priority.REBUILD, job, 0);
                w.pending(Priority.REBUILD);
                w.busy();
                w.cancel(Priority.REBUILD);
                w.lastOutcome(Priority.REBUILD);
            }
        };
        loop.run();
        assertEquals(0, meter.steadyState(loop, 10, null));
    }

    /** A job of slow chunks that counts how many threads are inside a chunk at once. */
    static final class SlowJob implements ComputeWorker.Job {
        final AtomicInteger inside = new AtomicInteger();
        final AtomicInteger maxInside = new AtomicInteger();
        final AtomicInteger chunks = new AtomicInteger();
        final List<String> threads = new ArrayList<>();
        final long chunkMs;

        SlowJob(long chunkMs) {
            this.chunkMs = chunkMs;
        }

        @Override
        public boolean runChunk() {
            int now = inside.incrementAndGet();
            maxInside.accumulateAndGet(now, Math::max);
            synchronized (threads) {
                String n = Thread.currentThread().getName() + "@" + System.identityHashCode(Thread.currentThread());
                if (!threads.contains(n)) {
                    threads.add(n);
                }
            }
            try {
                Thread.sleep(chunkMs);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } finally {
                inside.decrementAndGet();
            }
            chunks.incrementAndGet();
            return false;
        }
    }

    @Test
    public void aStopThatTimesOutThenAStartNeverRunsTwoThreadsOnOneJob() throws Exception {
        ComputeWorker w = ComputeWorker.threaded(System::nanoTime);
        SlowJob job = new SlowJob(60);
        w.start();
        try {
            w.post(Priority.REBUILD, job, 0);
            for (int i = 0; i < 2000 && job.inside.get() == 0; i++) {
                Thread.sleep(1);
            }
            assertTrue("the first chunk started", job.inside.get() > 0);
            assertFalse("the join times out inside a 60 ms chunk", w.stop(1));
            assertEquals(1, w.stopTimeouts());
            w.start(); // the job is still posted: the new thread must wait for the old one
            for (int i = 0; i < 2000 && job.chunks.get() < 6; i++) {
                Thread.sleep(1);
            }
            assertTrue("the new thread runs the job", job.chunks.get() >= 6);
            assertEquals("never two threads inside a chunk", 1, job.maxInside.get());
            assertEquals("the old thread and the new one each ran chunks, one after the other", 2,
                    job.threads.size());
        } finally {
            w.stop(2000);
        }
    }

    /** The message is read while the job still shows as posted, so no reader sees THREW without it. */
    @Test
    public void theErrorTextIsSetBeforeTheOutcomeShows() {
        ComputeWorker w = ComputeWorker.inline(() -> 0L);
        boolean[] posted = new boolean[1];
        w.post(Priority.REBUILD, () -> {
            throw new IllegalStateException() {
                @Override
                public String getMessage() {
                    posted[0] = w.pending(Priority.REBUILD);
                    return "bad row";
                }
            };
        }, 0);
        w.runInline(1);
        assertTrue("the outcome showed before its text", posted[0]);
        assertEquals(Outcome.THREW, w.lastOutcome(Priority.REBUILD));
        assertTrue(w.lastThrow(), w.lastThrow().contains("bad row"));
    }

    @Test
    public void aChunkThatThrowsAnErrorEndsItsJobAndTheThreadLives() throws Exception {
        ComputeWorker w = ComputeWorker.threaded(System::nanoTime);
        w.start();
        try {
            w.post(Priority.REBUILD, () -> {
                throw new OutOfMemoryError("surface array");
            }, 0);
            for (int i = 0; i < 2000 && w.pending(Priority.REBUILD); i++) {
                Thread.sleep(1);
            }
            assertFalse("the job is not left posted", w.pending(Priority.REBUILD));
            assertEquals(Outcome.THREW, w.lastOutcome(Priority.REBUILD));
            assertTrue(w.lastThrow(), w.lastThrow().contains("OutOfMemoryError"));
            RowJob next = new RowJob("n", 5, null);
            w.post(Priority.REBUILD, next, 0);
            for (int i = 0; i < 2000 && w.pending(Priority.REBUILD); i++) {
                Thread.sleep(1);
            }
            assertEquals("the thread lived on and ran the next job", Outcome.DONE, w.lastOutcome(Priority.REBUILD));
        } finally {
            assertTrue(w.stop(2000));
        }
    }
}
