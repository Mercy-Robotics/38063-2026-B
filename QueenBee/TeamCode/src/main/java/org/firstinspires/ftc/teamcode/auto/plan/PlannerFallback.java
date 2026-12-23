package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The rule planner: the answer when no plan is in time, and the search's rollout policy past its depth. It shoots when
 * full, when the held balls likely finish the TIP, or when no pickup fits; otherwise it takes the pickup with the best
 * balls per second that keeps the park reachable; otherwise, in AUTO, it parks. Ties go to generation order. No
 * allocation.
 */
public final class PlannerFallback {
    private final PlanNode tmp = new PlanNode();
    private final Task cand = new Task();
    private final Task best = new Task();

    /** Chooses a task for {@code n} into {@code out}; false when there is nothing to do. */
    public boolean choose(PlanNode n, TaskScorer sc, Task out) {
        if (n.parked) {
            return false;
        }
        WorldSnapshot root = sc.root();
        PlannerConfig c = sc.cfg();
        boolean auto = sc.auto();
        int held = n.held();
boolean haveShot = held > 0 && root.shooterOk && bestShot(n, sc);
if (haveShot) {
    out.copyFrom(best);
}
        double fillEq = VolleyModel.meanEq(n.pmf);
        double heldEq = n.heldPollen + n.heldNectar * c.nectarEq;
        boolean tipLikely = fillEq + heldEq * c.pollenHit >= c.tipThresholdEq;
        if (haveShot && (held >= VolleyModel.MAX_BALLS || tipLikely)) {
            return true;
        }
pickRate = 0.0;
if (held < VolleyModel.MAX_BALLS && root.intakeOk) {
    tryPick(n, sc, TaskKind.COLLECT_GARDEN, Lanes.GARDEN);
    tryPick(n, sc, TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP);
    tryPick(n, sc, TaskKind.COLLECT_LANE, Lanes.WALL_ROW);
    if (c.flowerPullAllowed && root.flowerToolOk) {
        for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
            tryPick(n, sc, TaskKind.FLOWER_PULL, f);
        }
    }
    for (int i = 0; i < root.seenCount; i++) {
        if ((n.seenTaken & (1 << i)) == 0) {
            tryPick(n, sc, TaskKind.COLLECT_SEEN, i);
        }
    }
    if (!auto) {
        tryPick(n, sc, TaskKind.COLLECT_LOADING_ZONE, 0);
    }
}
if (pickRate > 0.0) {
            out.copyFrom(pick);
            return true;
        }
if (haveShot) {
    return true;
}
if (auto) {
            int k = sc.bestPark(n.x, n.y, n.h);
            if (k < 0) {
                return false;
            }
            set(out, TaskKind.PARK, k, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k), false);
if (sc.apply(n, out, tmp, null, false) != TaskScorer.INFEASIBLE) {
    out.durationS = tmp.t - n.t;
    out.expectedPts = tmp.pts - n.pts;
    out.deadlineS = sc.parkDeadline();
}
return true;
}
return false;
    }

    private final Task pick = new Task();
    /** Balls per second of {@link #pick}; 0 for none. */ private double pickRate;

/** Keeps the pickup in {@link #pick} when it beats the best so far. */
private void tryPick(PlanNode n, TaskScorer sc, TaskKind kind, int target) {
        set(cand, kind, target, Double.NaN, Double.NaN, Double.NaN, false);
        if (kind == TaskKind.FLOWER_PULL) {
            set(cand, kind, target, PlanField.preX(target), PlanField.preY(target), PlanField.dockH(target), false);
        } else if (kind == TaskKind.COLLECT_GARDEN) {
            set(cand, kind, target, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y, PlanField.GARDEN_H, false);
        } else if (kind == TaskKind.COLLECT_LOADING_ZONE) {
            set(cand, kind, target, PlanField.parkX(1), PlanField.parkY(1), StrictMath.PI, false);
        }
if (sc.apply(n, cand, tmp, null, false) == TaskScorer.INFEASIBLE) {
    return;
}
int gained = tmp.held() - n.held();
double r = gained / (tmp.t - n.t + 0.3);
if (gained <= 0 || r <= pickRate) {
    return;
}
pickRate = r;
        if (Double.isNaN(cand.xM) || kind == TaskKind.COLLECT_SEEN) {
            cand.xM = tmp.x;
            cand.yM = tmp.y;
            cand.headingRad = tmp.h;
        }
keep(n, gained, pick);
    }

    /** The SHOOT whose last release comes first, into {@link #best}. */
    private boolean bestShot(PlanNode n, TaskScorer sc) {
        double bestEnd = Double.MAX_VALUE;
        boolean found = false;
        for (int s = -1; s < PlanField.PLANNER_SPOTS; s++) {
            if (s >= 0 && PlanField.spotAudience(s) != n.upAudience) {
                continue;
            }
            if (s < 0) {
                if (PlanField.shotQuality(n.x, n.y, n.h, n.upAudience) < 0.9) {
                    continue;
                }
                set(cand, TaskKind.SHOOT, PlanField.SPOT_HERE, n.x, n.y, n.h, false);
            } else {
                set(cand, TaskKind.SHOOT, s, PlanField.spotX(s), PlanField.spotY(s), PlanField.spotH(s),
                        PlanField.spotOnTheMove(s));
            }
            if (sc.apply(n, cand, tmp, null, false) == TaskScorer.INFEASIBLE) {
                continue;
            }
            if (tmp.t < bestEnd) {
bestEnd = tmp.t;
keep(n, sc.lastFired, best);
found = true;
            }
        }
        if (!found && sc.auto()) {
            int k = sc.bestPark(n.x, n.y, n.h);
            if (k >= 0) {
                set(cand, TaskKind.SHOOT, TaskScorer.SHOT_INTO_PARK + k, PlanField.parkX(k), PlanField.parkY(k),
                        PlanField.parkH(k), true);
if (sc.apply(n, cand, tmp, null, false) != TaskScorer.INFEASIBLE) {
    keep(n, sc.lastFired, best);
    found = true;
                }
            }
        }
        return found;
    }

/** Copies {@link #cand} into {@code to} with the outcome in {@link #tmp}. */
private void keep(PlanNode n, int count, Task to) {
    cand.count = count;
    cand.durationS = tmp.t - n.t;
    cand.expectedPts = tmp.pts - n.pts;
    cand.deadlineS = tmp.t;
    to.copyFrom(cand);
}
static void set(Task t, TaskKind kind, int target, double x, double y, double h, boolean onTheMove) {
        t.clear();
        t.kind = kind;
        t.targetId = target;
        t.xM = x;
        t.yM = y;
        t.headingRad = h;
        t.onTheMove = onTheMove;
    }
}
