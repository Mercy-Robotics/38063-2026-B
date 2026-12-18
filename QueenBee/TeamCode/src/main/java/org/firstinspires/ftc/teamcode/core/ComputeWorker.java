package org.firstinspires.ftc.teamcode.core;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicIntegerArray;
import java.util.concurrent.atomic.AtomicLongArray;
import java.util.concurrent.atomic.AtomicReferenceArray;
import java.util.concurrent.locks.LockSupport;

/**
 * The compute worker (ARCHITECTURE.md 5.2; M4 plan G3, the minimal version M6 extends for the planner): one thread, one
 * job at a time, chosen by priority between chunks. Three priorities: {@link Priority#PLAN} (reserved for the M6 planner,
 * the highest), {@link Priority#PATH} (live path re-plans, AUTONOMY.md 7), and {@link Priority#REBUILD} (the practice
 * shot-surface rebuild, the lowest). A job runs in chunks (one
 * elevation row for a rebuild); between chunks the worker checks the cancel flag, the time limit, and whether a
 * higher-priority job is waiting, so a rebuild never delays a plan by more than one chunk.
 * <p>
 * The worker never touches hardware, Kinetic, or a main-thread object: each job carries its own immutable inputs and
 * hands its result back through a {@link Mailbox}. A job keeps its own progress, so a cancelled job posted again
 * resumes where it stopped (the rebuild rule: START cancels, the next INIT resumes from the first unfinished row).
 * <p>
 * Two modes run the same job code: {@link #threaded} (the robot: one daemon thread at the normal priority, never
 * Android's background priority) and {@link #inline} (the sim and replay: {@link #runInline} runs chunks on the
 * caller's thread, so the bytes are the same and the run is deterministic). The loop-side calls ({@link #post},
 * {@link #cancel}, {@link #pending}, the counters) neither allocate nor block.
 * <p>
 * <b>Stop and restart (M4 review fix).</b> Each thread runs under its own run generation: {@link #stop} ends the
 * generation, so the old thread leaves after its current chunk even when a new {@link #start} follows at once, and a new
 * thread first waits for any old thread still finishing its chunk, so two threads never run chunks of one job at the
 * same time (a job's builders are not thread-safe). {@link #stop} reports a join that timed out
 * ({@link #stopTimeouts}). A chunk that throws anything (an {@code Error} too) ends its job with
 * {@link Outcome#THREW}; the thread keeps running.
 */
public final class ComputeWorker {
    /** Job priorities, highest first. */
    public enum Priority {
        /** Reserved for the M6 planner (Mode 1 plans, TeleOp spot and park jobs). */
        PLAN,
        /** A live path re-plan (AUTONOMY.md 3 and 7: {@code nav/PathService}), below a plan, above a rebuild. */
        PATH,
        /** The practice shot-surface rebuild: the lowest priority (ARCHITECTURE.md 9.3). */
        REBUILD
    }

    /** One worker job, run in chunks. Its inputs are its own copies; it never reads a main-thread object. */
    public interface Job {
        /** Runs one chunk; true when the job has finished (its result published). */
        boolean runChunk();
    }

    /** What happened to a job, reported by {@link #lastOutcome}. */
    public enum Outcome { NONE, DONE, CANCELLED, OVER_TIME, THREW }

    private static final Priority[] PRIORITIES = Priority.values();
    private static final int N = PRIORITIES.length;
    private static final Outcome[] OUTCOMES = Outcome.values();

    private final boolean threadedMode;
    /** The time limits' clock; an inline worker's can be bound to the sim's clock ({@link #bindNanos}). */
    private volatile NanoSource nanos;
    private final AtomicReferenceArray<Job> posted = new AtomicReferenceArray<>(N);
    /** Per-priority generation: a post or a cancel bumps it, so the worker sees a cancel even after a re-post. */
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
    /** The run generation: {@link #stop} and {@link #start} each move it, and a thread runs only in its own. */
    private final AtomicInteger runGen = new AtomicInteger();
    private volatile Thread thread;
    /** A stopped thread whose join timed out (still finishing its chunk), or null. */
    private Thread previous;
    private long stopTimeouts;

    private ComputeWorker(boolean threadedMode, NanoSource nanos) {
        this.threadedMode = threadedMode;
        this.nanos = nanos;
    }

    /** The robot's worker: call {@link #start()} once (INIT, not the loop) and {@link #stop()} when the OpMode ends. */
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

    /**
     * An inline worker's clock from now on (setup only, before any post; ignored by a threaded worker and for null).
     * {@code Robot} binds the sim's inline worker to the sim's clock, so the time limits (and a planner that reads
     * {@link #nanos}) count sim time and a run gives the same result every time, however fast the host runs.
     */
    public void bindNanos(NanoSource n) {
        if (!threadedMode && n != null) {
            nanos = n;
        }
    }

    /** The worker's clock (ns): the time limits' base. No allocation; either thread. */
    public long nanos() {
        return nanos.nanos();
    }

    /**
     * Starts the worker thread (threaded mode; a no-op inline or when already started). When an old thread is still
     * finishing its chunk after a {@link #stop} that timed out, the new thread waits for it before running anything.
     */
    public synchronized void start() {
        if (!threadedMode || thread != null) {
            return;
        }
        final int gen = runGen.incrementAndGet();
        final Thread prev = previous != null && previous.isAlive() ? previous : null;
        previous = prev;
        thread = new Thread(() -> threadMain(gen, prev), "QbComputeWorker");
        thread.setDaemon(true);
        // ARCHITECTURE.md 5.2: the normal priority, never Android's background group [VERIFY on SDK 12.0, FieldLab FL-02].
        thread.setPriority(Thread.NORM_PRIORITY);
        thread.start();
    }

    /**
     * Stops the worker thread after its current chunk and waits up to {@code waitMs} for it. Returns false when the
     * thread was still running at the end of the wait (counted in {@link #stopTimeouts}; it leaves after its chunk, and
     * the next {@link #start} waits for it).
     */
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

    /** Stops whose join timed out (the thread was still in a chunk). */
    public synchronized long stopTimeouts() {
        return stopTimeouts;
    }

    /**
     * Posts a job at a priority (replacing any job waiting at that priority) with a time limit counted from now
     * ({@code limitNs} 0 = none). Main thread only.
     */
    public void post(Priority p, Job job, long limitNs) {
        int i = p.ordinal();
        this.limitNs.set(i, limitNs);
        postedAtNs.set(i, nanos.nanos());
        cancelGen.incrementAndGet(i);
        posted.set(i, job);
        wake();
    }

    /** Cancels the job at a priority: it stops before its next chunk (a chunk in progress finishes). Main thread only. */
    public void cancel(Priority p) {
        int i = p.ordinal();
        cancelGen.incrementAndGet(i);
        Job j = posted.getAndSet(i, null);
        if (j != null) {
            cancelled.incrementAndGet(i);
            outcome.set(i, Outcome.CANCELLED.ordinal());
        }
    }

    /** True while a job at this priority is posted and not finished, cancelled, or dropped. */
    public boolean pending(Priority p) {
        return posted.get(p.ordinal()) != null;
    }

    /** True while any job is pending. */
    public boolean busy() {
        for (int i = 0; i < N; i++) {
            if (posted.get(i) != null) {
                return true;
            }
        }
        return false;
    }

    /**
     * Inline mode: runs up to {@code maxChunks} chunks on the caller's thread by the same rule as the thread (highest
     * priority first, checks between chunks). Returns the chunks run. Also usable in threaded mode before
     * {@link #start()} (tests).
     */
    public int runInline(int maxChunks) {
        int n = 0;
        while (n < maxChunks && runOne()) {
            n++;
        }
        return n;
    }

    // ------------------------------------------------------------------------------------------------------ counters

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

    /** The last outcome at a priority. */
    public Outcome lastOutcome(Priority p) {
        return OUTCOMES[outcome.get(p.ordinal())];
    }

    /** The class and message of the last job that threw (null = none). */
    public String lastThrow() {
        return lastThrow;
    }

    // ------------------------------------------------------------------------------------------------------ internals

    private void wake() {
        Thread t = thread;
        if (t != null) {
            LockSupport.unpark(t);
        }
    }

    private void threadMain(int gen, Thread prev) {
        // never two threads on one job: wait for a stopped thread that is still finishing its chunk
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
                if (posted.compareAndSet(i, j, null)) {
                    overTime.incrementAndGet(i);
                    outcome.set(i, Outcome.OVER_TIME.ordinal());
                }
                return true;
            }
            boolean finished;
            try {
                finished = j.runChunk();
            } catch (Throwable e) { // an Error too (a surface array out of memory): never a silent stalled job
                if (posted.compareAndSet(i, j, null)) {
                    threw.incrementAndGet(i);
                    outcome.set(i, Outcome.THREW.ordinal());
                }
                lastThrow = e.getClass().getSimpleName() + ": " + e.getMessage();
                return true;
            }
            chunks.incrementAndGet(i);
            // A cancel or a new post during the chunk bumped the generation: leave the slot to the main thread.
            if (finished && cancelGen.get(i) == gen && posted.compareAndSet(i, j, null)) {
                done.incrementAndGet(i);
                outcome.set(i, Outcome.DONE.ordinal());
            }
            return true;
        }
        return false;
    }
}
