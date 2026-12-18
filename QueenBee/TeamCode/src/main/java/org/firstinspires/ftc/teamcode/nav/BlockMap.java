package org.firstinspires.ftc.teamcode.nav;

/**
 * Live blocks on the leg graph (AUTO-PLANNER.md 10.2 and 10.4; AUTONOMY.md 7): a leg (ordered node pair, both
 * directions) or a node marked blocked until a match time, plus time-windowed soft costs (a partner lane busy from
 * {@code fromS} to {@code toS}). A stall or a short wall reading blocks the edge for 3 s; a partner preset adds lane
 * windows at INIT; an intent hint adds a node block. Fixed arrays, no allocation; one instance per robot.
 */
public final class BlockMap {
    /** Soft windows held at most. */
    public static final int MAX_WINDOWS = 16;
    /** A blocked edge from a stall or a short wall reading (s, AUTO-PLANNER.md 10.4). */
    public static final double STALL_BLOCK_S = 3.0;

    private final int nodes;
    private final double[] edgeUntilS;
    private final double[] nodeUntilS;
    private final int[] winA = new int[MAX_WINDOWS];
    private final int[] winB = new int[MAX_WINDOWS];
    private final double[] winFromS = new double[MAX_WINDOWS];
    private final double[] winToS = new double[MAX_WINDOWS];
    private final double[] winCostS = new double[MAX_WINDOWS];
    private int windows;

    public BlockMap(int nodes) {
        this.nodes = nodes;
        edgeUntilS = new double[nodes * nodes];
        nodeUntilS = new double[nodes];
        clear();
    }

    /** No blocks and no windows (a new OpMode). */
    public void clear() {
        for (int i = 0; i < edgeUntilS.length; i++) {
            edgeUntilS[i] = Double.NEGATIVE_INFINITY;
        }
        for (int i = 0; i < nodes; i++) {
            nodeUntilS[i] = Double.NEGATIVE_INFINITY;
        }
        windows = 0;
    }

    public int nodes() {
        return nodes;
    }

    /** Blocks the leg between {@code a} and {@code b} (both directions) until {@code untilS}. */
    public void blockEdge(int a, int b, double untilS) {
        if (!valid(a) || !valid(b)) {
            return;
        }
        edgeUntilS[a * nodes + b] = Math.max(edgeUntilS[a * nodes + b], untilS);
        edgeUntilS[b * nodes + a] = Math.max(edgeUntilS[b * nodes + a], untilS);
    }

    /** Blocks every leg into or out of node {@code n} until {@code untilS}. */
    public void blockNode(int n, double untilS) {
        if (valid(n)) {
            nodeUntilS[n] = Math.max(nodeUntilS[n], untilS);
        }
    }

    /** True when the leg a to b is blocked at {@code tS} (either end node, or the edge). */
    public boolean blocked(int a, int b, double tS) {
        if (!valid(a) || !valid(b)) {
            return true;
        }
        return edgeUntilS[a * nodes + b] > tS || nodeUntilS[a] > tS || nodeUntilS[b] > tS;
    }

    public boolean nodeBlocked(int n, double tS) {
        return !valid(n) || nodeUntilS[n] > tS;
    }

    /**
     * Adds a soft window: arriving over the leg a to b (either direction; -1 for any leg into {@code b}) between
     * {@code fromS} and {@code toS} costs {@code costS} more. Returns false when full (the window is dropped).
     */
    public boolean addWindow(int a, int b, double fromS, double toS, double costS) {
        if (windows >= MAX_WINDOWS || !valid(b) || a >= nodes) {
            return false;
        }
        winA[windows] = a;
        winB[windows] = b;
        winFromS[windows] = fromS;
        winToS[windows] = toS;
        winCostS[windows] = costS;
        windows++;
        return true;
    }

    /** The extra cost (s) of the leg a to b over the arrival window [departS, arriveS]. */
    public double windowCostS(int a, int b, double departS, double arriveS) {
        double c = 0.0;
        for (int i = 0; i < windows; i++) {
            boolean match = winB[i] == b && (winA[i] < 0 || winA[i] == a)
                    || winA[i] == b && winB[i] == a;
            if (match && arriveS >= winFromS[i] && departS <= winToS[i]) {
                c += winCostS[i];
            }
        }
        return c;
    }

    public int windowCount() {
        return windows;
    }

    private boolean valid(int n) {
        return n >= 0 && n < nodes;
    }
}
