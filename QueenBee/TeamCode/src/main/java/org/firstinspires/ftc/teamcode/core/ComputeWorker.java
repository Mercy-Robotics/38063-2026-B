package org.firstinspires.ftc.teamcode.core;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicIntegerArray;
import java.util.concurrent.atomic.AtomicLongArray;
import java.util.concurrent.atomic.AtomicReferenceArray;
import java.util.concurrent.locks.LockSupport;

/**
 * One worker thread, one job at a time, chosen by priority between chunks, so a rebuild never delays a plan by more
 * than one chunk. Jobs carry their own inputs, keep their own progress (a cancelled job posted again resumes), and
 * answer through a {@link Mailbox}.
 * {@link #threaded} runs a daemon thread; {@link #inline} runs the same code on the caller's thread, so the sim is
 * deterministic. The loop-side calls neither allocate nor block.
 * Each thread runs under its own run generation, and a new thread first waits for an old one still finishing its chunk,
 * so two threads never run one job at the same time.
 */
public final class ComputeWorker {
    /** Highest first: planner jobs, live path re-plans, then the practice shot-surface rebuild. */
    public enum Priority {
        PLAN,
        PATH,
        REBUILD
    }

    /** Work run in chunks. It never reads a main-thread object. */
    public interface Job {
        /** True when the job has finished and published its result. */
        boolean runChunk();
    }

    public enum Outcome { NONE, DONE, CANCELLED, OVER_TIME, THREW }

    private static final Priority[] PRIORITIES = Priority.values();
    private static final int N = PRIORITIES.length;
    private static final Outcome[] OUTCOMES = Outcome.values();
    /** In the slot while the worker writes a job's outcome. */
    private static final Job ENDING = () -> true;

    private final boolean threadedMode;
    private volatile NanoSource nanos;
    private final AtomicReferenceArray<Job> posted = new AtomicReferenceArray<>(N);
    /** A post or a cancel bumps it, so the worker sees a cancel even after a re-post. */
    private final AtomicIntegerArray cancelGen = new AtomicIntegerArray(N);
    private final AtomicLongArray limitNs = new AtomicLongArray(N);
    private final AtomicLongArray postedAtNs = new AtomicLongArray(N);
    private final AtomicLongArray chunks = new AtomicLongArray(N);
    private final AtomicLongArray done = new AtomicLongArray(N);
    private final AtomicLongArray cancelled = new AtomicLongArray(N);
    private final AtomicLongArray overTime = new AtomicLongArray(N);
    private final AtomicLongArray threw = new AtomicLongArray(N);
    private final AtomicIntegerArray outcome = new AtomicIntegerArray(N);
    private volatile String lastThrow;
    /** {@link #stop} and {@link #start} each move it; a thread runs only in its own. */
    private final AtomicInteger runGen = new AtomicInteger();
    private volatile Thread thread;
    /** A stopped thread still finishing its chunk, or null. */
    private Thread previous;
    private long stopTimeouts;

    private ComputeWorker(boolean threadedMode, NanoSource nanos) {
        this.threadedMode = threadedMode;
        this.nanos = nanos;
    }

    /** The robot's worker: call {@link #start()} in INIT and {@link #stop(long)} when the OpMode ends. */
    public static ComputeWorker threaded(NanoSource nanos) {
        return new ComputeWorker(true, nanos);
    }

    /** The sim and replay worker: nothing runs until {@link #runInline} is called. */
    public static ComputeWorker inline(NanoSource nanos) {
        return new ComputeWorker(false, nanos);
    }

    public boolean isThreaded() {
        return threadedMode;
    }

    /** Sets an inline worker's clock (setup only). The sim binds its own, so time limits count sim time. */
    public void bindNanos(NanoSource n) {
        if (!threadedMode && n != null) {
            nanos = n;
        }
    }

    /** The clock the time limits count (ns). */
    public long nanos() {
        return nanos.nanos();
    }

    public synchronized void start() {
        if (!threadedMode || thread != null) {
            return;
        }
        final int gen = runGen.incrementAndGet();
        final Thread prev = previous != null && previous.isAlive() ? previous : null;
        previous = prev;
        thread = new Thread(() -> threadMain(gen, prev), "QbComputeWorker");
        thread.setDaemon(true);
        // Never Android's background priority. [VERIFY on SDK 12.0, FieldLab FL-02]
        thread.setPriority(Thread.NORM_PRIORITY);
        thread.start();
    }

    /** Stops the thread after its current chunk; false when it was still running after {@code waitMs}. */
    public synchronized boolean stop(long waitMs) throws InterruptedException {
        runGen.incrementAndGet();
        Thread t = thread;
        thread = null;
        if (t == null) {
            return true;
        }
        LockSupport.unpark(t);
        t.join(waitMs);
        if (t.isAlive()) {
            previous = t;
            stopTimeouts++;
            return false;
        }
        return true;
    }

    public synchronized long stopTimeouts() {
        return stopTimeouts;
    }

    /**
     * Posts a job, replacing any waiting at that priority. {@code limitNs} counts from now; 0 = none. Main thread only.
     */
    public void post(Priority p, Job job, long limitNs) {
        int i = p.ordinal();
        this.limitNs.set(i, limitNs);
        postedAtNs.set(i, nanos.nanos());
        cancelGen.incrementAndGet(i);
        posted.set(i, job);
        wake();
    }

    /** Stops the job before its next chunk. Main thread only. */
    public void cancel(Priority p) {
        int i = p.ordinal();
        cancelGen.incrementAndGet(i);
        Job j = posted.getAndSet(i, null);
        if (j != null && j != ENDING) {
            cancelled.incrementAndGet(i);
            outcome.set(i, Outcome.CANCELLED.ordinal());
        }
    }

    public boolean pending(Priority p) {
        return posted.get(p.ordinal()) != null;
    }

    public boolean busy() {
        for (int i = 0; i < N; i++) {
            if (posted.get(i) != null) {
                return true;
            }
        }
        return false;
    }

    /** Runs up to {@code maxChunks} chunks on the caller's thread; returns the chunks run. */
    public int runInline(int maxChunks) {
        int n = 0;
        while (n < maxChunks && runOne()) {
            n++;
        }
        return n;
    }

    public long chunks(Priority p) {
        return chunks.get(p.ordinal());
    }

    public long finished(Priority p) {
        return done.get(p.ordinal());
    }

    public long cancelledCount(Priority p) {
        return cancelled.get(p.ordinal());
    }

    public long overTimeCount(Priority p) {
        return overTime.get(p.ordinal());
    }

    public long threwCount(Priority p) {
        return threw.get(p.ordinal());
    }

    public Outcome lastOutcome(Priority p) {
        return OUTCOMES[outcome.get(p.ordinal())];
    }

    /** The last job exception, or null. */
    public String lastThrow() {
        return lastThrow;
    }

    private void wake() {
        Thread t = thread;
        if (t != null) {
            LockSupport.unpark(t);
        }
    }

    private void threadMain(int gen, Thread prev) {
        while (prev != null && prev.isAlive()) {
            try {
                prev.join();
            } catch (InterruptedException e) {
                return;
            }
        }
        while (runGen.get() == gen) {
            if (!runOne()) {
                LockSupport.park(this);
            }
        }
    }

    /** Runs one chunk of the highest-priority job; false when nothing is pending. */
    private boolean runOne() {
        for (int i = 0; i < N; i++) {
            Job j = posted.get(i);
            if (j == null) {
                continue;
            }
            int gen = cancelGen.get(i);
            long limit = limitNs.get(i);
            if (limit > 0 && nanos.nanos() - postedAtNs.get(i) > limit) {
                end(i, j, Outcome.OVER_TIME, overTime);
                return true;
            }
            boolean finished;
            try {
                finished = j.runChunk();
            } catch (Throwable e) { // an Error too: never a silent stalled job
                lastThrow = e.getClass().getSimpleName() + ": " + e.getMessage(); // before the outcome shows
                end(i, j, Outcome.THREW, threw);
                return true;
            }
            chunks.incrementAndGet(i);
            // A cancel or a new post during the chunk bumped the generation: leave the slot to the main thread.
            if (finished && cancelGen.get(i) == gen) {
                end(i, j, Outcome.DONE, done);
            }
            return true;
        }
        return false;
    }

    /** Ends a job that is still posted: pending until its outcome shows, and the outcome shows before its count. */
    private void end(int i, Job j, Outcome o, AtomicLongArray count) {
        if (posted.compareAndSet(i, j, ENDING)) {
            outcome.set(i, o.ordinal());
            count.incrementAndGet(i);
            posted.compareAndSet(i, ENDING, null);
        }
    }
}
