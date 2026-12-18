package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.QbTuning;

/**
 * The receding-horizon search (AUTO-PLANNER.md 8.2 to 8.5; AUTONOMY.md 6): depth-first over the {@link TaskMenu} to
 * {@code maxDepth} tasks with at most {@code maxCandidates} per node and {@code maxChanceSplits} chance splits per path,
 * the leaves valued by a {@link PlannerFallback} rollout to the end of the horizon plus the {@link TaskScorer#terminal}
 * value. A path's value is its expected points; the first task also gets the commitment bonus when it is the running
 * one. Ties keep menu order (then the task id, through the menu's generation order).
 * <p>
 * Work is bounded by a fixed node budget ({@code QbTuning.Planner.MAX_NODES}): past it, nodes are valued as leaves
 * without expanding. The nodes live in a fixed pool used as a stack, so a search allocates nothing. The search runs in
 * chunks, one root candidate per chunk ({@link #begin}, {@link #expandRoot}, {@link #finish}), so a plan job yields to
 * the worker between candidates. One instance per thread.
 */
public final class HorizonSearch {
    public static final int MAX_DEPTH = 4;
    /** Candidates kept per node at most (the tunable's ceiling). */
    public static final int MAX_KEEP = 8;
    /** Rollout steps past the depth at most. */
    public static final int ROLLOUT_STEPS = 10;
    /** The tie-breaker: points per second of the leaf's time (small against any real gain). */
    public static final double TIE_PTS_PER_S = 0.02;

    private final PlanNode[] pool;
    private int top;
    final Task[][] menus = new Task[MAX_DEPTH + 1][MAX_KEEP];
    /** best[d]: the best task sequence from the node being expanded at depth d (set by {@link #expand}). */
    private final Task[][] best = new Task[MAX_DEPTH + 2][PlanResult.MAX_SEQUENCE];
    private final int[] bestLen = new int[MAX_DEPTH + 2];
    /** cont[d]: the continuation after the task {@link #valueOf} applied at depth d (the likelier branch's). */
    private final Task[][] cont = new Task[MAX_DEPTH + 2][PlanResult.MAX_SEQUENCE];
    private final int[] contLen = new int[MAX_DEPTH + 2];
    /** The best root sequence so far. */
    private final Task[] rootSeq = new Task[PlanResult.MAX_SEQUENCE];
    private int rootSeqLen;
    private final TaskMenu menu = new TaskMenu();
    private final TaskScorer scorer = new TaskScorer();
    private final PlannerFallback rollout = new PlannerFallback();
    private final Task rolloutTask = new Task();
    private final PlanNode rollA = new PlanNode();
    private final PlanNode rollB = new PlanNode();
    final double[] rootValue = new double[MAX_KEEP];
    private final boolean[] rootFeasible = new boolean[MAX_KEEP];

    private PlannerConfig cfg;
    private PlanNode root;
    private int rootCount;
    private int bestRoot;
    private double bestValue;
    /** Nodes expanded and leaves valued in the current search. */
    public int nodes;
    /** The node count the running root candidate may reach. */
    private int rootLimit;
    public int leaves;

    public HorizonSearch() {
        this(QbTuning.Planner.MAX_NODES);
    }

    public HorizonSearch(int poolSize) {
        int size = Math.max(poolSize, 4 * (MAX_DEPTH + 2));
        pool = new PlanNode[size];
        for (int i = 0; i < size; i++) {
            pool[i] = new PlanNode();
        }
        for (int d = 0; d <= MAX_DEPTH; d++) {
            for (int i = 0; i < MAX_KEEP; i++) {
                menus[d][i] = new Task();
            }
        }
        for (int d = 0; d < MAX_DEPTH + 2; d++) {
            for (int i = 0; i < PlanResult.MAX_SEQUENCE; i++) {
                best[d][i] = new Task();
                cont[d][i] = new Task();
            }
        }
        for (int i = 0; i < PlanResult.MAX_SEQUENCE; i++) {
            rootSeq[i] = new Task();
        }
    }

    public TaskScorer scorer() {
        return scorer;
    }

    /** Starts a search on {@code snap} (the job's own copy) and builds the root menu. */
    public void begin(WorldSnapshot snap, PlannerConfig c, TimingModel timing) {
        cfg = c;
        scorer.bind(c, timing, snap);
        top = 0;
        nodes = 0;
        leaves = 0;
        root = pool[top++];
        root.fromSnapshot(snap, c);
        rootCount = menu.build(root, scorer, menus[0], Math.min(c.maxCandidates, MAX_KEEP));
        nodes = 1;
        bestRoot = -1;
        bestValue = -Double.MAX_VALUE;
        rootSeqLen = 0;
        for (int i = 0; i < MAX_KEEP; i++) {
            rootValue[i] = -Double.MAX_VALUE;
            rootFeasible[i] = false;
        }
    }

    public int rootCount() {
        return rootCount;
    }

    /** Values root candidate {@code i} (one chunk). */
    public void expandRoot(int i) {
        if (i < 0 || i >= rootCount) {
            return;
        }
        Task t = menus[0][i];
        // each root candidate gets an equal share of the nodes left, so a late candidate is never cut to a leaf
        rootLimit = nodes + (cfg.maxNodes - nodes) / (rootCount - i);
        double v = valueOf(root, t, 0);
        if (Double.isNaN(v)) {
            return;
        }
        v += scorer.commitBonus(t);
        rootValue[i] = v;
        rootFeasible[i] = true;
        if (v > bestValue + 1e-9) {
            bestValue = v;
            bestRoot = i;
            rootSeqLen = prepend(t, cont[0], contLen[0], rootSeq);
        }
    }

    /**
     * The value of applying {@code t} at {@code node} (depth {@code d} of the node), NaN when infeasible. On return
     * {@code cont[d]} holds the best continuation after {@code t} (the likelier branch's after a chance split).
     */
    private double valueOf(PlanNode node, Task t, int d) {
        contLen[d] = 0;
        if (top + 2 > pool.length) {
            return Double.NaN;
        }
        PlanNode a = pool[top++];
        PlanNode b = pool[top++];
        double v;
        int r = scorer.apply(node, t, a, b, true);
        if (r == TaskScorer.INFEASIBLE) {
            v = Double.NaN;
        } else if (r == TaskScorer.SPLIT) {
            double p = scorer.pSplit;
            boolean keepA = p >= 0.5;
            double va = expand(a, d + 1);
            if (keepA) {
                contLen[d] = copy(best[d + 1], bestLen[d + 1], cont[d]);
            }
            double vb = expand(b, d + 1);
            if (!keepA) {
                contLen[d] = copy(best[d + 1], bestLen[d + 1], cont[d]);
            }
            v = p * va + (1.0 - p) * vb;
        } else {
            v = expand(a, d + 1);
            contLen[d] = copy(best[d + 1], bestLen[d + 1], cont[d]);
        }
        top -= 2;
        return v;
    }

    private static int copy(Task[] from, int len, Task[] to) {
        int n = Math.min(len, PlanResult.MAX_SEQUENCE);
        for (int k = 0; k < n; k++) {
            to[k].copyFrom(from[k]);
        }
        return n;
    }

    /** {@code to} = {@code first} then {@code rest}; returns the length. */
    private static int prepend(Task first, Task[] rest, int restLen, Task[] to) {
        to[0].copyFrom(first);
        int n = Math.min(restLen, PlanResult.MAX_SEQUENCE - 1);
        for (int k = 0; k < n; k++) {
            to[k + 1].copyFrom(rest[k]);
        }
        return n + 1;
    }

    /** The value of a node at depth {@code d}; on return {@code best[d]} is its best task sequence. */
    private double expand(PlanNode n, int d) {
        nodes++;
        bestLen[d] = 0;
        if (n.parked || d >= Math.min(cfg.maxDepth, MAX_DEPTH) || nodes >= rootLimit) {
            return leaf(n);
        }
        Task[] m = menus[d];
        int count = menu.build(n, scorer, m, Math.min(cfg.maxCandidates, MAX_KEEP));
        double bestV = Double.NaN;
        for (int i = 0; i < count; i++) {
            double v = valueOf(n, m[i], d);
            if (Double.isNaN(v)) {
                continue;
            }
            if (Double.isNaN(bestV) || v > bestV + 1e-9) {
                bestV = v;
                bestLen[d] = prepend(m[i], cont[d], contLen[d], best[d]);
            }
        }
        if (Double.isNaN(bestV)) {
            bestLen[d] = 0;
            return leaf(n);
        }
        return bestV;
    }

    /** A leaf: the rollout's points past this node plus the terminal value. */
    private double leaf(PlanNode n) {
        leaves++;
        rollA.copyFrom(n);
        for (int s = 0; s < ROLLOUT_STEPS && !rollA.parked; s++) {
            if (!scorer.auto() && rollA.t >= scorer.windowEnd()) {
                break;
            }
            if (!rollout.choose(rollA, scorer, rolloutTask)) {
                break;
            }
            if (scorer.apply(rollA, rolloutTask, rollB, null, false) == TaskScorer.INFEASIBLE) {
                break;
            }
            rollA.copyFrom(rollB);
        }
        // ties go to the plan that gets there sooner
        return rollA.pts + scorer.terminal(rollA) - TIE_PTS_PER_S * rollA.t;
    }

    /** Writes the result (call after the last {@link #expandRoot}). */
    public void finish(PlanResult out, long snapshotSeq, long worldVersion, Horizon h, long computeNs) {
        out.clear();
        out.snapshotSeq = snapshotSeq;
        out.worldVersion = worldVersion;
        out.horizon = h;
        out.nodes = nodes;
        out.leaves = leaves;
        out.computeNs = computeNs;
        if (bestRoot < 0) {
            out.valid = false;
            return;
        }
        out.valid = true;
        out.fallback = false;
        out.first.copyFrom(rootSeq[0]);
        int n = Math.min(rootSeqLen, PlanResult.MAX_SEQUENCE);
        for (int k = 0; k < n; k++) {
            out.sequence(k).copyFrom(rootSeq[k]);
        }
        out.sequenceLength = n;
        out.objective = bestValue;
        // the top candidates by value (ties: menu order)
        int c = 0;
        for (int pass = 0; pass < PlanResult.MAX_CANDIDATES; pass++) {
            int bi = -1;
            for (int i = 0; i < rootCount; i++) {
                if (!rootFeasible[i] || taken(i, c)) {
                    continue;
                }
                if (bi < 0 || rootValue[i] > rootValue[bi] + 1e-9) {
                    bi = i;
                }
            }
            if (bi < 0) {
                break;
            }
            out.candidateKind[c] = menus[0][bi].kind.ordinal();
            out.candidateObjective[c] = rootValue[bi];
            picked[c] = bi;
            c++;
        }
        out.candidateCount = c;
    }

    private final int[] picked = new int[PlanResult.MAX_CANDIDATES];

    private boolean taken(int i, int c) {
        for (int k = 0; k < c; k++) {
            if (picked[k] == i) {
                return true;
            }
        }
        return false;
    }

    /** The whole search in one call (tests, the fallback check, the desktop sim). */
    public void search(WorldSnapshot snap, PlannerConfig c, TimingModel timing, PlanResult out) {
        begin(snap, c, timing);
        for (int i = 0; i < rootCount; i++) {
            expandRoot(i);
        }
        finish(out, snap.seq, snap.worldVersion, snap.horizon, 0L);
    }
}
