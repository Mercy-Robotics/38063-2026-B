package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.core.NanoSource;

/**
 * The plan job. Its first chunk after a post takes the newest snapshot and builds the root menu; each chunk values one
 * root candidate; the last (or the first past {@code planTimeoutMs}) publishes the result. A newer post restarts the
 * search. Runs on one thread at a time; no allocation.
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
            search.finish(w, snap.seq, snap.horizon, elapsed);
            w.seq = ++published;
            output.publish();
            running = false;
            return true;
        }
        return false;
    }
}
