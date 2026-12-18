package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.game.ParkSpots;

/**
 * The candidate tasks of a node (AUTO-PLANNER.md 8.1; AUTONOMY.md 6.1 and 6.2), in generation order: SHOOT (the best two
 * spots for the up side, from here, on the move into PARK), FLOWER_PULL, COLLECT_GARDEN, COLLECT_LANE (the partner row,
 * the wall row), COLLECT_SEEN (the nearest seen singles), COLLECT_LOADING_ZONE, WAIT_FOR_TIP, RELOCALIZE, SCAN, YIELD,
 * FLOWER_NECTAR, PARK. Each is tried once through the {@link TaskScorer} (infeasible ones drop) and ranked by its
 * value rate (points and resources gained per second); the menu keeps the best {@code maxCandidates}, always with the
 * best PARK in AUTO. Ties keep generation order. Preallocated; zero allocation.
 */
public final class TaskMenu {
    /** Raw candidates generated at most. */
    public static final int MAX_MENU = 24;

    private final Task[] raw = new Task[MAX_MENU];
    private final double[] rate = new double[MAX_MENU];
    private final int[] order = new int[MAX_MENU];
    private final PlanNode tmp = new PlanNode();
    private int n;

    public TaskMenu() {
        for (int i = 0; i < MAX_MENU; i++) {
            raw[i] = new Task();
        }
    }

    /**
     * Builds the menu of {@code node} into {@code out} (at least {@code max} preallocated tasks) and returns its size.
     */
    public int build(PlanNode node, TaskScorer sc, Task[] out, int max) {
        n = 0;
        PlannerConfig c = sc.cfg();
        WorldSnapshot root = sc.root();
        boolean auto = sc.auto();
        if (node.parked) {
            return 0;
        }
        if (node.held() > 0 && root.shooterOk) {
            int b1 = -1;
            int b2 = -1;
            double r1 = -Double.MAX_VALUE;
            double r2 = -Double.MAX_VALUE;
            int first = n;
            for (int s = 0; s < PlanField.PLANNER_SPOTS; s++) {
                if (PlanField.spotAudience(s) != node.upAudience) {
                    continue;
                }
                if (add(node, sc, TaskKind.SHOOT, s, PlanField.spotX(s), PlanField.spotY(s), PlanField.spotH(s),
                        PlanField.spotOnTheMove(s))) {
                    double r = rate[n - 1];
                    if (r > r1) {
                        b2 = b1;
                        r2 = r1;
                        b1 = n - 1;
                        r1 = r;
                    } else if (r > r2) {
                        b2 = n - 1;
                        r2 = r;
                    }
                }
            }
            // keep only the best two spots (AUTO-PLANNER.md 8.1)
            int keep = first;
            for (int i = first; i < n; i++) {
                if (i == b1 || i == b2) {
                    if (keep != i) {
                        raw[keep].copyFrom(raw[i]);
                        rate[keep] = rate[i];
                    }
                    keep++;
                }
            }
            n = keep;
            if (PlanField.shotQuality(node.x, node.y, node.h, node.upAudience) >= 0.9) {
                add(node, sc, TaskKind.SHOOT, PlanField.SPOT_HERE, node.x, node.y, node.h, false);
            }
            if (auto) {
                int k = sc.bestPark(node.x, node.y, node.h);
                if (k >= 0) {
                    add(node, sc, TaskKind.SHOOT, TaskScorer.SHOT_INTO_PARK + k, PlanField.parkX(k), PlanField.parkY(k),
                            PlanField.parkH(k), true);
                }
            }
        }
        if (c.flowerPullAllowed && root.flowerToolOk) {
            for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
                add(node, sc, TaskKind.FLOWER_PULL, f, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f), false);
            }
        }
        if (node.garden >= 0.5) {
            add(node, sc, TaskKind.COLLECT_GARDEN, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y,
                    PlanField.GARDEN_H, false);
        }
        if (node.drop >= 0.5) {
            add(node, sc, TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN, false);
        }
        if (node.wallRow >= 0.5) {
            add(node, sc, TaskKind.COLLECT_LANE, Lanes.WALL_ROW, Double.NaN, Double.NaN, Double.NaN, false);
        }
        int seenAdded = 0;
        for (int i = 0; i < root.seenCount && seenAdded < 2; i++) {
            if ((node.seenTaken & (1 << i)) == 0 && add(node, sc, TaskKind.COLLECT_SEEN, i, root.seenX[i],
                    root.seenY[i], 0.0, false)) {
                seenAdded++;
            }
        }
        if (!auto && root.loadingZoneExp >= 0.5) {
            add(node, sc, TaskKind.COLLECT_LOADING_ZONE, 0, PlanField.parkX(ParkSpots.MID), PlanField.parkY(ParkSpots.MID),
                    StrictMath.PI, false);
        }
        if (!node.partnerVolleyDone) {
            add(node, sc, TaskKind.WAIT_FOR_TIP, 0, node.x, node.y, node.h, false);
        }
        if (!node.poseTrusted) {
            add(node, sc, TaskKind.RELOCALIZE, 0, PlanField.spotX(PlanField.SPOT_A2), PlanField.spotY(PlanField.SPOT_A2),
                    StrictMath.PI / 2.0, false);
        }
        if (!auto) {
            add(node, sc, TaskKind.SCAN, Lanes.WALL_ROW, node.x, node.y, node.h, false);
            add(node, sc, TaskKind.YIELD, 0, node.x, node.y, node.h, false);
            if (sc.horizon() == Horizon.ENDGAME && c.flowerLobAllowed) {
                for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
                    add(node, sc, TaskKind.FLOWER_NECTAR, f, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f),
                            false);
                }
            }
        }
        int parkIdx = -1;
        if (auto) {
            int k = sc.bestPark(node.x, node.y, node.h);
            if (k >= 0 && add(node, sc, TaskKind.PARK, k, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k),
                    false)) {
                parkIdx = n - 1;
            }
        }
        // rank: rate descending, ties in generation order (insertion sort, n is small)
        for (int i = 0; i < n; i++) {
            order[i] = i;
        }
        for (int i = 1; i < n; i++) {
            int o = order[i];
            int j = i - 1;
            while (j >= 0 && rate[order[j]] < rate[o]) {
                order[j + 1] = order[j];
                j--;
            }
            order[j + 1] = o;
        }
        int m = Math.min(n, max);
        boolean parkIn = parkIdx < 0;
        for (int i = 0; i < m; i++) {
            out[i].copyFrom(raw[order[i]]);
            if (order[i] == parkIdx) {
                parkIn = true;
            }
        }
        if (!parkIn && m > 0) {
            out[m - 1].copyFrom(raw[parkIdx]);
        }
        return m;
    }

    /** Tries one candidate; true (and appended) when feasible. */
    private boolean add(PlanNode node, TaskScorer sc, TaskKind kind, int target, double x, double y, double h,
                        boolean onTheMove) {
        if (n >= MAX_MENU) {
            return false;
        }
        Task t = raw[n];
        t.clear();
        t.kind = kind;
        t.targetId = target;
        t.xM = x;
        t.yM = y;
        t.headingRad = h;
        t.onTheMove = onTheMove;
        int r = sc.apply(node, t, tmp, null, false);
        if (r == TaskScorer.INFEASIBLE) {
            return false;
        }
        if (Double.isNaN(t.xM)) {
            t.xM = tmp.x;
            t.yM = tmp.y;
            t.headingRad = tmp.h;
        }
        if (kind == TaskKind.COLLECT_SEEN) {
            t.xM = tmp.x;
            t.yM = tmp.y;
            t.headingRad = tmp.h;
        }
        double dt = tmp.t - node.t;
        double gain = tmp.pts + sc.terminal(tmp) - node.pts - sc.terminal(node);
        t.durationS = dt;
        t.expectedPts = tmp.pts - node.pts;
        t.count = kind == TaskKind.SHOOT ? sc.lastFired : Math.max(0, tmp.held() - node.held());
        t.deadlineS = kind == TaskKind.PARK ? sc.parkDeadline() : tmp.t;
        rate[n] = gain / (Math.max(0.0, dt) + 0.3);
        n++;
        return true;
    }
}
