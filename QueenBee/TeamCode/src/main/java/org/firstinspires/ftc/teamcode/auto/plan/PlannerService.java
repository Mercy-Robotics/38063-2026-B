package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.core.NanoSource;

/**
 * The {@link TaskPlanner} over {@link HorizonSearch} on the compute worker (AUTONOMY.md 6.5): {@link #post} copies the
 * snapshot into an input mailbox and posts the one {@link PlanJob} at {@link ComputeWorker.Priority#PLAN}; the job
 * publishes into an output mailbox; {@link #poll} copies the newest result. Each mailbox has one writer and one reader
 * (main to worker, worker to main), so nothing is shared unsafely and nothing blocks. The config is an immutable object
 * handed over by a volatile reference. On the robot the worker is threaded; in the sim it runs inline at step 12. The
 * loop-side calls allocate nothing.
 */
public final class PlannerService implements TaskPlanner {
    private final ComputeWorker worker;
    private final Mailbox<WorldSnapshot> input = new Mailbox<>(WorldSnapshot::new);
    private final Mailbox<PlanResult> output = new Mailbox<>(PlanResult::new);
    private final PlanJob job;
    private volatile PlannerConfig cfg;
    private long lastPolled;

    public PlannerService(ComputeWorker worker, NanoSource nanos, PlannerConfig cfg, LegTimes legs) {
        this.worker = worker;
        this.cfg = cfg;
        this.job = new PlanJob(input, output, this, nanos, new TimingModel(legs), QbTuning.Planner.MAX_NODES);
    }

    /** A new config (main thread; built only when a planner tunable changed). The next search uses it. */
    public void setConfig(PlannerConfig c) {
        cfg = c;
    }

    public PlannerConfig config() {
        return cfg;
    }

    @Override
    public void post(WorldSnapshot snapshot, Horizon horizon) {
        WorldSnapshot w = input.writeSlot();
        w.copyFrom(snapshot);
        w.horizon = horizon;
        input.publish();
        // the worker drops a job far past its time (the job publishes its best at planTimeoutMs itself)
        worker.post(ComputeWorker.Priority.PLAN, job, (long) (cfg.planTimeoutMs * 4e6));
    }

    @Override
    public boolean poll(PlanResult out) {
        if (!output.poll()) {
            return false;
        }
        PlanResult r = output.read();
        if (r.seq <= lastPolled) {
            return false;
        }
        lastPolled = r.seq;
        out.copyFrom(r);
        return true;
    }

    @Override
    public boolean busy() {
        return worker.pending(ComputeWorker.Priority.PLAN);
    }

    /** The worker this planner posts on. */
    public ComputeWorker worker() {
        return worker;
    }
}
