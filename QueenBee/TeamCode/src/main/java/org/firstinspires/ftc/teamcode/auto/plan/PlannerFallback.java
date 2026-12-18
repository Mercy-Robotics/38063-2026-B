package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The rule planner (AUTO-PLANNER.md 8.7): the answer when no plan is in time ({@code PLAN_TIMEOUT_MS}), and the
 * search's rollout policy past its depth (so the search's leaves see the rest of the period, not a cliff). One task
 * from a node in a few leg evaluations:
 * <ol>
 *   <li>Parked: nothing.</li>
 *   <li>Holding balls and (full, or the held balls likely finish the TIP, or no pickup fits): SHOOT at the spot whose
 *   last release comes first.</li>
 *   <li>Otherwise the pickup with the best balls-per-second that still leaves the park reachable (GARDEN, partner row,
 *   wall row, FLOWER pull, seen singles; the LOADING ZONE in TeleOp).</li>
 *   <li>Otherwise SHOOT if holding; in AUTO, otherwise PARK (on the move with a volley when that fits).</li>
 * </ol>
 * Deterministic: ties go to generation order. Main thread or worker; zero allocation.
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
        double shotEnd = haveShot ? tmp.t : Double.MAX_VALUE;
        if (haveShot) {
            out.copyFrom(best);
        }
        double fillEq = VolleyModel.meanEq(n.pmf);
        double heldEq = n.heldPollen + n.heldNectar * c.nectarEq;
        boolean tipLikely = fillEq + heldEq * c.pollenHit >= c.tipThresholdEq;
        if (haveShot && (held >= VolleyModel.MAX_BALLS || tipLikely)) {
            return true;
        }
        // the best pickup by balls per second
        boolean havePick = false;
        double bestRate = 0.0;
        if (held < VolleyModel.MAX_BALLS && root.intakeOk) {
            havePick |= tryPick(n, sc, TaskKind.COLLECT_GARDEN, Lanes.GARDEN, bestRate);
            if (havePick) {
                bestRate = lastRate;
            }
            if (tryPick(n, sc, TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, bestRate)) {
                havePick = true;
                bestRate = lastRate;
            }
            if (tryPick(n, sc, TaskKind.COLLECT_LANE, Lanes.WALL_ROW, bestRate)) {
                havePick = true;
                bestRate = lastRate;
            }
            if (c.flowerPullAllowed && root.flowerToolOk) {
                for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
                    if (tryPick(n, sc, TaskKind.FLOWER_PULL, f, bestRate)) {
                        havePick = true;
                        bestRate = lastRate;
                    }
                }
            }
            for (int i = 0; i < root.seenCount; i++) {
                if ((n.seenTaken & (1 << i)) == 0 && tryPick(n, sc, TaskKind.COLLECT_SEEN, i, bestRate)) {
                    havePick = true;
                    bestRate = lastRate;
                }
            }
            if (!auto && tryPick(n, sc, TaskKind.COLLECT_LOADING_ZONE, 0, bestRate)) {
                havePick = true;
                bestRate = lastRate;
            }
        }
        if (havePick) {
            out.copyFrom(pick);
            return true;
        }
        if (haveShot) {
            out.copyFrom(best);
            return true;
        }
        if (auto) {
            int k = sc.bestPark(n.x, n.y, n.h);
            if (k < 0) {
                return false;
            }
            set(out, TaskKind.PARK, k, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k), false);
            if (sc.apply(n, out, tmp, null, false) != TaskScorer.INFEASIBLE) {
                fillTimes(n, out, sc);
                return true;
            }
            // too late for the guard's margin: park anyway (never refuse the park)
            return true;
        }
        return shotEnd < Double.MAX_VALUE;
    }

    private final Task pick = new Task();
    private double lastRate;

    private boolean tryPick(PlanNode n, TaskScorer sc, TaskKind kind, int target, double beat) {
        set(cand, kind, target, Double.NaN, Double.NaN, Double.NaN, false);
        if (kind == TaskKind.FLOWER_PULL) {
            set(cand, kind, target, PlanField.preX(target), PlanField.preY(target), PlanField.dockH(target), false);
        } else if (kind == TaskKind.COLLECT_GARDEN) {
            set(cand, kind, target, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y, PlanField.GARDEN_H, false);
        } else if (kind == TaskKind.COLLECT_LOADING_ZONE) {
            set(cand, kind, target, PlanField.parkX(1), PlanField.parkY(1), StrictMath.PI, false);
        }
        if (sc.apply(n, cand, tmp, null, false) == TaskScorer.INFEASIBLE) {
            return false;
        }
        int gained = tmp.held() - n.held();
        if (gained <= 0) {
            return false;
        }
        double r = gained / (tmp.t - n.t + 0.3);
        if (r <= beat) {
            return false;
        }
        lastRate = r;
        if (Double.isNaN(cand.xM) || kind == TaskKind.COLLECT_SEEN) {
            cand.xM = tmp.x;
            cand.yM = tmp.y;
            cand.headingRad = tmp.h;
        }
        cand.count = gained;
        cand.durationS = tmp.t - n.t;
        cand.expectedPts = tmp.pts - n.pts;
        cand.deadlineS = tmp.t;
        pick.copyFrom(cand);
        return true;
    }

    /** The SHOOT whose last release comes first (into {@link #best}; {@link #tmp} holds its child). */
    private boolean bestShot(PlanNode n, TaskScorer sc) {
        double bestEnd = Double.MAX_VALUE;
        boolean found = false;
        double endTmp = 0.0;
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
                endTmp = tmp.t;
                cand.count = sc.lastFired;
                cand.durationS = tmp.t - n.t;
                cand.expectedPts = tmp.pts - n.pts;
                cand.deadlineS = tmp.t;
                best.copyFrom(cand);
                found = true;
            }
        }
        if (sc.auto()) {
            int k = sc.bestPark(n.x, n.y, n.h);
            if (k >= 0) {
                set(cand, TaskKind.SHOOT, TaskScorer.SHOT_INTO_PARK + k, PlanField.parkX(k), PlanField.parkY(k),
                        PlanField.parkH(k), true);
                if (!found && sc.apply(n, cand, tmp, null, false) != TaskScorer.INFEASIBLE) {
                    endTmp = tmp.t;
                    cand.count = sc.lastFired;
                    cand.durationS = tmp.t - n.t;
                    cand.expectedPts = tmp.pts - n.pts;
                    cand.deadlineS = tmp.t;
                    best.copyFrom(cand);
                    found = true;
                }
            }
        }
        tmp.t = endTmp;
        return found;
    }

    private void fillTimes(PlanNode n, Task t, TaskScorer sc) {
        t.durationS = tmp.t - n.t;
        t.expectedPts = tmp.pts - n.pts;
        t.deadlineS = sc.parkDeadline();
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
