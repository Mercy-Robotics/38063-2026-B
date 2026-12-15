package org.firstinspires.ftc.shared.bench;

/**
 * K5: a worst-case planner search on a synthetic task table (TEST-PLAN.md 8.4 FL-03): a full depth-first search with
 * branching 6, 3, 8, 3, so 6 + 18 + 144 + 432 = 600 nodes and 432 complete sequences, each node charged travel time
 * (a square root) and task time against a time budget, the best sequence by points minus a small time cost. The task
 * table (24 tasks on a synthetic 3 by 3 square, durations, points) is filled once in setup.
 */
public final class K5PlannerSearch implements Kernel {
    static final int TASKS = 24;
    static final int[] BRANCHING = {6, 3, 8, 3};
    /** Nodes and sequences per call (asserted by the kernel test). */
    static final int NODES = 600;
    static final int SEQUENCES = 432;
    static final double SPEED = 1.2;

    private double[] tx;
    private double[] ty;
    private double[] duration;
    private double[] points;
    private int[] base;
    private int nodes;
    private int leaves;
    private double best;
    private double budget;

    @Override
    public String id() {
        return "K5";
    }

    @Override
    public void setup() {
        tx = new double[TASKS];
        ty = new double[TASKS];
        duration = new double[TASKS];
        points = new double[TASKS];
        for (int t = 0; t < TASKS; t++) {
            tx[t] = 0.5 + (t % 5) * 0.5;
            ty[t] = 0.25 + (t / 5) * 0.6;
            duration[t] = 1 + (t % 4) * 0.5;
            points[t] = 3 + (t * 7) % 10;
        }
        base = new int[]{0, 6, 9, 17};
    }

    @Override
    public long call(int i) {
        nodes = 0;
        leaves = 0;
        best = Double.NEGATIVE_INFINITY;
        budget = 14 + (i & 7);
        double sx = 0.2 + 0.1 * (i % 5);
        double sy = 0.2 + 0.1 * ((i / 5) % 5);
        search(0, sx, sy, 0, 0, -1);
        return Double.doubleToLongBits(best) + 1000L * nodes + leaves;
    }

    private void search(int depth, double x, double y, double t, double score, int prev) {
        if (depth == BRANCHING.length) {
            leaves++;
            double v = score - 0.01 * t;
            if (v > best) {
                best = v;
            }
            return;
        }
        for (int k = 0; k < BRANCHING[depth]; k++) {
            nodes++;
            int task = (base[depth] + k + (prev < 0 ? 0 : prev)) % TASKS;
            double dx = tx[task] - x;
            double dy = ty[task] - y;
            double t2 = t + Math.sqrt(dx * dx + dy * dy) / SPEED + duration[task];
            double s2 = t2 <= budget ? score + points[task] : score;
            search(depth + 1, tx[task], ty[task], t2, s2, task);
        }
    }

    /** Nodes visited by the last call. */
    int lastNodes() {
        return nodes;
    }

    /** Complete sequences scored by the last call. */
    int lastSequences() {
        return leaves;
    }

    @Override
    public int callsPerRun() {
        return 33_000;
    }

    @Override
    public int warmupCalls() {
        return 16_000;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K5;
    }
}
