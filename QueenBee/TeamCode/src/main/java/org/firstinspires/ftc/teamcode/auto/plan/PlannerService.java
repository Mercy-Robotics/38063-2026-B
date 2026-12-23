package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.core.NanoSource;

/**
 * The {@link TaskPlanner} over {@link HorizonSearch} on the compute worker. Each mailbox has one writer and one reader
 * (main to worker, worker to main), so nothing blocks. The loop-side calls allocate nothing.
 */
public final class PlannerService implements TaskPlanner {
    private final ComputeWorker worker;
    private final Mailbox<WorldSnapshot> input = new Mailbox<>(WorldSnapshot::new);
    private final Mailbox<PlanResult> output = new Mailbox<>(PlanResult::new);
    private final PlanJob job;
    private final PlannerConfig cfg;
    private long lastPolled;

    public PlannerService(ComputeWorker worker, NanoSource nanos, PlannerConfig cfg, LegTimes legs) {
        this.worker = worker;
        this.cfg = cfg;
        this.job = new PlanJob(input, output, this, nanos, new TimingModel(legs), PlannerConfig.MAX_NODES);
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
        // the worker drops a job far past its time; the job itself publishes its best at planTimeoutMs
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
}
