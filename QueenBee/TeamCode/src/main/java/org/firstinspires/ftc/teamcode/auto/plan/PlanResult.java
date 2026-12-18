package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * One finished plan (AUTO-PLANNER.md 8.2): the chosen first task, the best sequence (for the preview), the top
 * candidates, and the bookkeeping that decides whether the result is still usable (AUTO-PLANNER.md 8.5). Preallocated;
 * the worker fills a Mailbox slot, the loop copies it. Contract file: only the integrator changes it.
 */
public final class PlanResult {
    public static final int MAX_SEQUENCE = 4;
    public static final int MAX_CANDIDATES = 3;

    public boolean valid;
    /** Result sequence number (0 = none). */
    public long seq;
    /** The snapshot it was planned from, and that snapshot's world version. */
    public long snapshotSeq;
    public long worldVersion;
    public Horizon horizon = Horizon.AUTO;
    /** True when the rule fallback made it (no search). */
    public boolean fallback;
    /** The first task (the one to run). */
    public final Task first = new Task();
    private final Task[] sequence = new Task[MAX_SEQUENCE];
    public int sequenceLength;
    /** The sequence's objective value J (points). */
    public double objective;
    public final int[] candidateKind = new int[MAX_CANDIDATES];
    public final double[] candidateObjective = new double[MAX_CANDIDATES];
    public int candidateCount;
    public int nodes;
    public int leaves;
    public long computeNs;

    public PlanResult() {
        for (int i = 0; i < MAX_SEQUENCE; i++) {
            sequence[i] = new Task();
        }
    }

    /** Task {@code i} of the best sequence (0 is {@link #first}'s copy). */
    public Task sequence(int i) {
        return sequence[i];
    }

    public void clear() {
        valid = false;
        seq = 0;
        snapshotSeq = 0;
        worldVersion = 0;
        horizon = Horizon.AUTO;
        fallback = false;
        first.clear();
        for (int i = 0; i < MAX_SEQUENCE; i++) {
            sequence[i].clear();
        }
        sequenceLength = 0;
        objective = 0.0;
        for (int i = 0; i < MAX_CANDIDATES; i++) {
            candidateKind[i] = 0;
            candidateObjective[i] = 0.0;
        }
        candidateCount = 0;
        nodes = 0;
        leaves = 0;
        computeNs = 0;
    }

    /** Copies every field of {@code o}. No allocation. */
    public void copyFrom(PlanResult o) {
        valid = o.valid;
        seq = o.seq;
        snapshotSeq = o.snapshotSeq;
        worldVersion = o.worldVersion;
        horizon = o.horizon;
        fallback = o.fallback;
        first.copyFrom(o.first);
        for (int i = 0; i < MAX_SEQUENCE; i++) {
            sequence[i].copyFrom(o.sequence[i]);
        }
        sequenceLength = o.sequenceLength;
        objective = o.objective;
        for (int i = 0; i < MAX_CANDIDATES; i++) {
            candidateKind[i] = o.candidateKind[i];
            candidateObjective[i] = o.candidateObjective[i];
        }
        candidateCount = o.candidateCount;
        nodes = o.nodes;
        leaves = o.leaves;
        computeNs = o.computeNs;
    }
}
