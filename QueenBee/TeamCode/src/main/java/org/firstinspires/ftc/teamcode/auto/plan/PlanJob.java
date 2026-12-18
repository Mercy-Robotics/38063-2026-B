package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.core.NanoSource;

/**
 * The plan job on the compute worker's PLAN priority (AUTO-PLANNER.md 4.1 and 8.5; AUTONOMY.md 6.5). Its first chunk
 * after a post takes the newest snapshot from the input mailbox (the main thread's copy) and builds the root menu; each
 * chunk then values one root candidate; the last chunk (or the first past {@code planTimeoutMs}) publishes the result
 * into the output mailbox. A newer post restarts the search at the next chunk. Compute time comes from the injected
 * {@link NanoSource} (never the wall clock in a pure package). Runs on one thread at a time (the worker's rule); zero
 * allocation.
 */
public final class PlanJob implements ComputeWorker.Job {
    private final Mailbox<WorldSnapshot> input;
    private final Mailbox<PlanResult> output;
    private final PlannerService service;
    private final NanoSource nanos;
    private final TimingModel timing;
    private final WorldSnapshot snap = new WorldSnapshot();
    private final HorizonSearch search;
    private PlannerConfig cfg;
    private boolean running;
    private int next;
    private long startNs;
    private long published;

    PlanJob(Mailbox<WorldSnapshot> input, Mailbox<PlanResult> output, PlannerService service, NanoSource nanos,
            TimingModel timing, int poolSize) {
        this.input = input;
        this.output = output;
        this.service = service;
        this.nanos = nanos;
        this.timing = timing;
        this.search = new HorizonSearch(poolSize);
    }

    @Override
    public boolean runChunk() {
        if (input.poll()) {
            snap.copyFrom(input.read());
            cfg = service.config();
            startNs = nanos.nanos();
            search.begin(snap, cfg, timing);
            next = 0;
            running = true;
        }
        if (!running) {
            return true;
        }
        if (next < search.rootCount()) {
            search.expandRoot(next);
            next++;
        }
        long elapsed = nanos.nanos() - startNs;
        boolean late = elapsed >= (long) (cfg.planTimeoutMs * 1e6);
        if (next >= search.rootCount() || late) {
            PlanResult w = output.writeSlot();
            search.finish(w, snap.seq, snap.worldVersion, snap.horizon, elapsed);
            w.seq = ++published;
            output.publish();
            running = false;
            return true;
        }
        return false;
    }

    /** Root candidates the current search has (tests). */
    int rootCount() {
        return search.rootCount();
    }
}
