package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.game.RuleGuards;

/**
 * The AUTO's decisions: which task runs next, in Mode 1 (the planner) or Mode 2 (a {@link TaskScript}). The robot and
 * the desktop task sim both drive it. <ul> <li><b>Predictive post:</b> when a task starts, the state expected at its
 * end is posted, so the next plan is usually ready in time. It is used only if the real end state matches; otherwise
 * the real state is posted.</li> <li><b>Fallback:</b> with no usable plan within {@code planTimeoutMs}, the {@link
 * PlannerFallback} rules answer.</li> <li><b>Re-plans:</b> on a {@link ReplanTriggers} reason; a fresh plan with
 * another first task replaces the running one.</li> <li><b>Park guard:</b> preempts in both modes; once parked, nothing
 * more runs.</li> </ul> Main thread only; no allocation after construction.
 */
public final class AutoDirector {
    public static final int KEEP = 0;
    public static final int START = 1;
    public static final int HOLD = 2;
    public static final int MODE_PLANNER = 1;
    public static final int MODE_SCRIPT = 2;
    /** A projection off by more than this (s) is stale. */
    public static final double STALE_TIME_S = 2.0;
    /** Moved this far from the start pose (m): LEAVE is under way. */
    public static final double LEFT_START_M = 0.15;

    private final TaskPlanner planner;
    private final TimingModel timing;
    private PlannerConfig cfg;
    private final TaskScorer scorer = new TaskScorer();
    private final PlannerFallback fallback = new PlannerFallback();
    private final ReplanTriggers triggers = new ReplanTriggers();
    private final PlanNode node = new PlanNode();
    private final PlanNode proj = new PlanNode();
    private final WorldSnapshot projSnap = new WorldSnapshot();
    private final WorldSnapshot actualSnap = new WorldSnapshot();
    private final PlanResult result = new PlanResult();
    private final PlanResult next = new PlanResult();
    private final PlanResult actual = new PlanResult();
    private final Task switchTask = new Task();

    private int mode = MODE_PLANNER;
    private TaskScript script;
    /** Shots put in before one pull: the CELL seen up, then the other one, as that view may be wrong. */
    private static final int MAX_SHOTS_FIRST = 3;

    /** A lane sweep, the aim and each shot (s), and the balls that tip a CELL less half of one. */
    private static final double LANE_S = 0.8;
    private static final double AIM_S = 0.5;
    private static final double SHOT_S = 0.4;
    /** A last volley that has begun may end this much later than one that has not (s). */
    private static final double COMMIT_S = 0.4;
    private static final double TIP_FILL = 7.5;
    /** A NECTAR's weight in POLLEN. */
    private static final double NECTAR_BALLS = 5.0 / 3.0;
    private final Task step = new Task();
    private final double[] lane = new double[Lanes.OUT_LEN];

    private int scriptIdx;
    private int shotsFirst;
    private boolean pullFailed;
    private boolean shotAudience;
    private long seq;
    private long projectedSeq = -1;
    private long actualSeq = -1;
    private boolean nextValid;
    private boolean haveActual;
    private boolean waitingActual;
    private double postedAtS;
    private boolean pendingSwitch;
    private boolean parking;
    private boolean parkedDone;
    private int pullsDone;
    private boolean dropRowTaken;
    private boolean gardenTaken;
    private boolean started;
    /** The balls aboard are the first TIP's NECTAR. */
    private boolean spillHeld;
    /** What the up CELL holds (POLLEN) once the running volley, and once the last one, is in; and which CELL that was. */
    private double volleyFill;
    private double shotFill;
    private boolean shotUpAudience;
    private double startX;
    private double startY;
    private boolean leftStart;
    private boolean initPosted;
    /** Whether the last started task came from the rule fallback. */
    public boolean lastFallback;
    /** The last re-plan reason ({@link ReplanTriggers} code). */
    public int lastReason;
    /** The last plan's node count and compute time. */
    public int lastNodes;
    public long lastComputeNs;
    /** Plans used, fallbacks used, and plans that arrived (counters). */
    public int plansUsed;
    public int fallbacksUsed;
    public int plansReceived;

    public AutoDirector(TaskPlanner planner, LegTimes legs, PlannerConfig cfg) {
        this.planner = planner;
        this.timing = new TimingModel(legs);
        this.cfg = cfg;
    }

    public void setConfig(PlannerConfig c) {
        cfg = c;
    }

    public PlannerConfig config() {
        return cfg;
    }

    /** Mode 2 needs a script; without one it stays Mode 1. */
    public void select(int m, TaskScript s) {
        mode = m == MODE_SCRIPT && s != null ? MODE_SCRIPT : MODE_PLANNER;
        script = s;
    }

    public int mode() {
        return mode;
    }

    public void reset() {
        scriptIdx = 0;
        shotsFirst = 0;
        pullFailed = false;
        projectedSeq = -1;
        actualSeq = -1;
        nextValid = false;
        haveActual = false;
        waitingActual = false;
        pendingSwitch = false;
        parking = false;
        parkedDone = false;
        pullsDone = 0;
        dropRowTaken = false;
        gardenTaken = false;
        started = false;
        leftStart = false;
        initPosted = false;
        triggers.reset();
        lastFallback = false;
        lastReason = 0;
        plansUsed = 0;
        fallbacksUsed = 0;
        plansReceived = 0;
    }

    /** INIT: plans from the start snapshot once, so the plan is ready at START. */
    public void initPlan(WorldSnapshot snap) {
        if (mode != MODE_PLANNER || initPosted) {
            return;
        }
        initPosted = true;
        snap.tS = 0.0;
        bookkeep(snap, false, null);
        postActual(snap, 0.0);
        waitingActual = true;
    }

    /** Call once per ended task. */
    public void taskEnded(Task t, boolean succeeded) {
        if (!succeeded) {
            pullFailed = t.kind == TaskKind.FLOWER_PULL;
            return;
        }
        switch (t.kind) {
            case FLOWER_PULL:
                shotsFirst = 0;
                pullsDone++;
                break;
            case COLLECT_LANE:
                if (t.targetId == Lanes.PARTNER_DROP) {
                    dropRowTaken = true;
                }
                spillHeld = t.targetId == Lanes.SPILL_ROW;
                break;
            case COLLECT_GARDEN:
                gardenTaken = true;
                break;
            case PARK:
                parkedDone = true;
                break;
            case SHOOT:
                spillHeld = false;
                shotFill = volleyFill;
                if (t.targetId >= TaskScorer.SHOT_INTO_PARK) {
                    parkedDone = true;
                }
                break;
            default:
                break;
        }
    }

    public boolean parked() {
        return parkedDone;
    }

    public boolean parking() {
        return parking;
    }

    /** The scorer, bound to the last snapshot. */
    public TaskScorer scorer() {
        return scorer;
    }

    private void bookkeep(WorldSnapshot snap, boolean running, Task current) {
        if (!started) {
            started = true;
            startX = snap.xM;
            startY = snap.yM;
        }
        double dx = snap.xM - startX;
        double dy = snap.yM - startY;
        if (dx * dx + dy * dy > LEFT_START_M * LEFT_START_M) {
            leftStart = true;
        }
        if (snap.midTip) {
            shotFill = 0.0;
        }
        snap.pullsDone = pullsDone;
        snap.dropRowTaken = dropRowTaken;
        snap.gardenTaken = gardenTaken;
        snap.leftStart = leftStart;
        snap.parked = parkedDone;
        snap.commitKind = running && current != null ? current.kind.ordinal() : -1;
        snap.commitTarget = running && current != null ? current.targetId : -1;
        scorer.bind(cfg, timing, snap);
    }

    /**
     * One decision while {@code current} runs ({@code running}) or idle. {@code distToGoalM} is its leg's distance to
     * go (NaN when none). Returns {@link #KEEP}, {@link #START} ({@code out} is the task to start, replacing any
     * running one), or {@link #HOLD} (nothing to run: stand still).
     */
    public int update(WorldSnapshot snap, double tS, boolean running, Task current, double distToGoalM, Task out) {
        bookkeep(snap, running, current);
        triggers.watchPose(snap.xM, snap.yM, snap.vxMps, snap.vyMps, tS, cfg);
        while (planner.poll(result)) {
            received(running, current);
        }
        if (parkedDone) {
            return running ? KEEP : HOLD;
        }
        boolean auto = snap.horizon == Horizon.AUTO;
        if (auto && !parking && ParkGuard.due(scorer, tS, snap.xM, snap.yM, snap.headingRad)
                && !tipFirst(snap, tS, running)) {
            parking = true;
            return startPark(snap, out);
        }
        if (parking) {
            return running ? KEEP : startPark(snap, out);
        }
        if (mode == MODE_SCRIPT) {
            return running ? KEEP : scriptStep(snap, tS, out);
        }
        if (running) {
            if (pendingSwitch) {
                pendingSwitch = false;
                if (!(distToGoalM < cfg.noReplanM)) {
                    out.copyFrom(switchTask);
                    began(out, snap, tS, false);
                    return START;
                }
            }
            int reason = triggers.check(snap, tS, cfg, distToGoalM);
            if (reason != ReplanTriggers.NONE) {
                lastReason = reason;
                postActual(snap, tS);
            }
            return KEEP;
        }
        // idle: the projected plan if the world matches it, else a plan of the real state, else the rules
        if (nextValid && matchesProjection(snap, tS)) {
            nextValid = false;
            out.copyFrom(next.first);
            began(out, snap, tS, false);
            plansUsed++;
            return START;
        }
        if (haveActual) {
            haveActual = false;
            if (actual.valid) {
                out.copyFrom(actual.first);
                began(out, snap, tS, false);
                plansUsed++;
                return START;
            }
            return startFallback(snap, tS, out);
        }
        if (!waitingActual) {
            postActual(snap, tS);
            waitingActual = true;
            return HOLD;
        }
        if (tS - postedAtS <= cfg.planTimeoutMs / 1000.0) {
            return HOLD;
        }
        waitingActual = false;
        return startFallback(snap, tS, out);
    }

    private void received(boolean running, Task current) {
        plansReceived++;
        lastNodes = result.nodes;
        lastComputeNs = result.computeNs;
        if (result.snapshotSeq == projectedSeq) {
            next.copyFrom(result);
            nextValid = result.valid;
        } else if (result.snapshotSeq == actualSeq) {
            if (running && current != null) {
                if (result.valid && (result.first.kind != current.kind || result.first.targetId != current.targetId)) {
                    switchTask.copyFrom(result.first);
    pendingSwitch = true;
}
} else {
actual.copyFrom(result);
haveActual = true;
}
waitingActual = false;
        }
    }

    private boolean matchesProjection(WorldSnapshot s, double tS) {
        if (s.heldCount != projSnap.heldCount || s.ourUpIsAudience != projSnap.ourUpIsAudience) {
            return false;
        }
        double dx = s.xM - projSnap.xM;
        double dy = s.yM - projSnap.yM;
        if (dx * dx + dy * dy > cfg.stalePoseM * cfg.stalePoseM) {
            return false;
        }
        return StrictMath.abs(tS - projSnap.tS) <= STALE_TIME_S;
    }

    private void postActual(WorldSnapshot snap, double tS) {
        actualSnap.copyFrom(snap);
        actualSnap.seq = ++seq;
        actualSnap.tS = tS;
        actualSeq = actualSnap.seq;
        planner.post(actualSnap, actualSnap.horizon);
        triggers.posted(snap, tS);
        postedAtS = tS;
    }

    /** In Mode 1, posts the state expected at the task's end. */
    private void began(Task t, WorldSnapshot snap, double tS, boolean fromFallback) {
        lastFallback = fromFallback;
        if (fromFallback) {
            fallbacksUsed++;
        }
        pendingSwitch = false;
        nextValid = false;
        haveActual = false;
        waitingActual = false;
        if (mode != MODE_PLANNER || t.kind == TaskKind.PARK) {
            return;
        }
        node.fromSnapshot(snap, cfg);
        if (scorer.apply(node, t, proj, null, false) == TaskScorer.INFEASIBLE || proj.parked) {
            return;
        }
        projSnap.copyFrom(snap);
        projSnap.seq = ++seq;
        projSnap.tS = proj.t;
        projSnap.xM = proj.x;
        projSnap.yM = proj.y;
        projSnap.headingRad = proj.h;
        projSnap.vxMps = 0.0;
        projSnap.vyMps = 0.0;
        projSnap.heldPollen = proj.heldPollen;
        projSnap.heldNectar = proj.heldNectar;
        projSnap.heldUnknown = 0;
        projSnap.heldCount = proj.held();
        projSnap.ourUpIsAudience = proj.upAudience;
        projSnap.midTip = false;
        System.arraycopy(proj.pmf, 0, projSnap.fillPmf, 0, VolleyModel.BINS);
        projSnap.gardenExp = proj.garden;
        projSnap.partnerDropExp = proj.drop;
        projSnap.wallRowExp = proj.wallRow;
        projSnap.wallRowNectar = proj.wallRowNectar;
        projSnap.wallRowXMin = proj.wallRowXMin;
        projSnap.wallRowXMax = proj.wallRowXMax;
        projSnap.flowerPollen[0] = proj.flower[0];
        projSnap.flowerPollen[1] = proj.flower[1];
for (int f = 0; f < PlanField.OUR_FLOWERS; f++) {
    if (proj.flower[f] <= 0.0) {
        projSnap.flowerState[f] = 2;
    }
}
        projSnap.pullsDone = proj.pullsDone;
        projSnap.dropRowTaken = dropRowTaken || t.kind == TaskKind.COLLECT_LANE && t.targetId == Lanes.PARTNER_DROP;
        projSnap.gardenTaken = gardenTaken || t.kind == TaskKind.COLLECT_GARDEN;
        projSnap.leftStart = proj.leftStart;
        projSnap.spun = proj.spun;
        projSnap.commitKind = -1;
        projSnap.commitTarget = -1;
        projectedSeq = projSnap.seq;
        planner.post(projSnap, projSnap.horizon);
        triggers.posted(snap, tS); // watch for news against the real state at the task's start
    }

    private int startFallback(WorldSnapshot snap, double tS, Task out) {
        node.fromSnapshot(snap, cfg);
        if (!fallback.choose(node, scorer, out)) {
            return HOLD;
        }
        if (out.kind == TaskKind.PARK) {
            parking = true;
        }
        began(out, snap, tS, true);
        return START;
    }

    private int startPark(WorldSnapshot snap, Task out) {
        int k = scorer.bestPark(snap.xM, snap.yM, snap.headingRad);
        if (k < 0) {
            return HOLD;
        }
        PlannerFallback.set(out, TaskKind.PARK, k, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k), false);
        out.deadlineS = scorer.parkDeadline();
        node.fromSnapshot(snap, cfg);
        if (scorer.apply(node, out, proj, null, false) != TaskScorer.INFEASIBLE) {
            out.durationS = proj.t - node.t;
            out.expectedPts = proj.pts - node.pts;
        }
        pendingSwitch = false;
        nextValid = false;
        return START;
    }

    /** The script's next volley still completes a TIP, and the robot then parks in time at its usual speed (not the p90). */
    private boolean tipFirst(WorldSnapshot snap, double tS, boolean running) {
        if (mode != MODE_SCRIPT) {
            return false;
        }
        double fill = shotFill(snap);
        double t = tS;
        double x = snap.xM;
        double y = snap.yM;
        double h = snap.headingRad;
        // a row's balls enter side by side and count as fewer
        int balls = spillHeld ? Math.max(1, snap.heldCount) : snap.heldCount;
        double load = spillHeld ? Lanes.SPILL_BALLS * NECTAR_BALLS : balls;
        for (int i = running ? Math.max(0, scriptIdx - 1) : scriptIdx; i < script.length(); i++) {
            script.step(i, step);
            if (step.kind == TaskKind.COLLECT_LANE && balls >= RuleGuards.MAX_CONTROL - 1) {
                if (running && i == scriptIdx - 1 && step.targetId == Lanes.SPILL_ROW) {
                    load = Lanes.SPILL_BALLS * NECTAR_BALLS; // just taken in
                }
                continue; // skipped by the script step too
            }
            if (step.kind == TaskKind.COLLECT_LANE && Lanes.lane(step.targetId, snap, cfg, lane)) {
                t += timing.leg(x, y, h, lane[Lanes.EX], lane[Lanes.EY], lane[Lanes.H]) + (running && i == scriptIdx - 1 ? balls > 0 ? 0.0 : 0.5 * LANE_S : LANE_S);
                x = lane[Lanes.EX];
                y = lane[Lanes.EY];
                h = lane[Lanes.H];
                boolean spill = step.targetId == Lanes.SPILL_ROW;
                balls = spill ? Lanes.SPILL_BALLS : RuleGuards.MAX_CONTROL;
                load = spill ? balls * NECTAR_BALLS : balls;
            } else if (step.kind == TaskKind.SHOOT && step.targetId >= 0 && step.targetId < PlanField.PLANNER_SPOTS) {
                if (PlanField.shotQuality(x, y, h, PlanField.spotAudience(step.targetId)) < 1.0) {
                    t += timing.leg(x, y, h, step.xM, step.yM, step.headingRad) + AIM_S; // else it shoots right there, aimed already
                }
                t += SHOT_S * balls;
                if (running && i == scriptIdx - 1 && snap.heldCount < RuleGuards.MAX_CONTROL - 1) {
                    t -= COMMIT_S; // under way: the last balls tip it
                }
                return balls > 0 && fill + load >= TIP_FILL
                        && t + (scorer.parkCostP90(x, y, h) - cfg.parkSettleS) / cfg.timeP90Factor <= TaskScorer.AUTO_END_S - cfg.endStopMarginS;
            } else {
                return false;
            }
        }
        return false;
    }

    /** What the up CELL holds, in POLLEN. */
    private static double fill(WorldSnapshot snap) {
        double fill = 0.0;
        for (int i = 0; i < snap.fillPmf.length; i++) {
            fill += i * snap.fillPmf[i] / 3.0;
        }
        return fill;
    }

    /** The same with the last volley in, which may still be in the air. */
    private double shotFill(WorldSnapshot snap) {
        return snap.ourUpIsAudience == shotUpAudience ? Math.max(shotFill, fill(snap)) : fill(snap);
    }

    private int scriptStep(WorldSnapshot snap, double tS, Task out) {
        node.fromSnapshot(snap, cfg);
        if (pullFailed && node.held() > 0 && shotsFirst < MAX_SHOTS_FIRST && scriptIdx > 0) {
            scriptIdx--; // a ball the count had missed came up: shoot it, then pull; any other failed pull is not tried again
        }
        pullFailed = false;
        while (script != null && scriptIdx < script.length()) {
            script.step(scriptIdx, out);
            if (out.kind == TaskKind.FLOWER_PULL && node.held() > 0) {
                // a pull with balls aboard would break G407: shoot them first, then the pull
                if (shotsFirst < MAX_SHOTS_FIRST && nearestShot(snap, cellFirst(snap), out)) {
                    shotAudience = cellFirst(snap);
                    shotsFirst++;
                    out.count = RuleGuards.MAX_CONTROL; // a floor row may be counted short
                    finishScript(out);
                    return START;
                }
            }
            boolean tip = tipFirst(snap, tS, false);
            scriptIdx++;
            if (out.kind == TaskKind.FLOWER_PULL && node.held() > 0) {
                continue;
            }
            if (out.kind == TaskKind.COLLECT_LANE && node.held() >= RuleGuards.MAX_CONTROL - 1) {
                continue; // a stop for one ball: too slow, and the row is four wide (G407)
            }
            if (out.kind == TaskKind.SHOOT && out.targetId < TaskScorer.SHOT_INTO_PARK) {
                if (node.held() == 0) {
                    continue;
                }
                int s = out.targetId;
                if (s >= 0 && snap.tipDue && PlanField.spotAudience(s) != snap.ourUpIsAudience) {
                    // the count has the up CELL about to tip: the spot of the other one is right
                    finishScript(out);
                    return START;
                }
                shotFill = shotFill(snap);
                shotUpAudience = snap.ourUpIsAudience;
                volleyFill = shotFill + node.held();
                if (s >= 0 && (PlanField.spotAudience(s) != upAfterTip(snap) || goodShotHere(snap))) {
                    int count = out.count; // a fire-all step stays fire-all
                    nearestShot(snap, upAfterTip(snap), out); // the actual up CELL
                    out.count = count;
                }
            }
            if (out.kind == TaskKind.PARK) {
                parking = true;
                finishScript(out);
                return START;
            }
            if (out.kind == TaskKind.FLOWER_PULL) {
                // not skipped for a low guess of what is left, which a false robot track near it can give: only for time
                int f = out.targetId;
                double end = node.t + cfg.flowerPullS + timing.leg(node.x, node.y, node.h, PlanField.preX(f),
                        PlanField.preY(f), PlanField.dockH(f));
                if (!scorer.parkReachable(end, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f))) {
                    continue;
                }
            } else if (!tip && scorer.apply(node, out, proj, null, false) == TaskScorer.INFEASIBLE) {
                continue;
            }
            finishScript(out);
            return START;
        }
        // the script ran out
        parking = true;
        return startPark(snap, out);
    }

    private void finishScript(Task out) {
        boolean ownDuration = (out.kind == TaskKind.YIELD || out.kind == TaskKind.WAIT_FOR_TIP) && out.durationS > 0.0;
        if (scorer.apply(node, out, proj, null, false) != TaskScorer.INFEASIBLE) {
            if (!ownDuration) {
                out.durationS = proj.t - node.t;
            }
            out.expectedPts = proj.pts - node.pts;
            if (out.kind == TaskKind.SHOOT && out.count == 0) {
                out.count = scorer.lastFired;
            }
        }
        lastFallback = false;
    }

    /** The CELL a shot can score in next: while a TIP is due or under way, the other one. */
    private static boolean upAfterTip(WorldSnapshot snap) {
        return snap.midTip || snap.tipDue ? !snap.ourUpIsAudience : snap.ourUpIsAudience;
    }

    private boolean cellFirst(WorldSnapshot snap) {
        boolean up = upAfterTip(snap);
        return shotsFirst > 0 && shotAudience == up ? !up : up;
    }

    /** The robot already stands in the team cone and range of that CELL. */
    private static boolean goodShotHere(WorldSnapshot snap) {
        return PlanField.shotQuality(snap.xM, snap.yM, snap.headingRad, upAfterTip(snap)) >= 1.0;
    }

    /** From here when that is a good shot, else the SHOOT spot of that CELL with the shortest leg, into {@code out}. */
    private boolean nearestShot(WorldSnapshot snap, boolean up, Task out) {
        if (PlanField.shotQuality(snap.xM, snap.yM, snap.headingRad, up) >= 1.0) {
            PlannerFallback.set(out, TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN, false);
            return true;
        }
        int best = -1;
        double bestT = Double.MAX_VALUE;
        for (int s = 0; s < PlanField.PLANNER_SPOTS; s++) {
            if (PlanField.spotAudience(s) != up || PlanField.spotOnTheMove(s)) {
                continue;
            }
            double t = timing.leg(snap.xM, snap.yM, snap.headingRad, PlanField.spotX(s), PlanField.spotY(s),
                    PlanField.spotH(s));
            if (t < bestT) {
                bestT = t;
                best = s;
            }
        }
        if (best < 0) {
            return false;
        }
        PlannerFallback.set(out, TaskKind.SHOOT, best, PlanField.spotX(best), PlanField.spotY(best),
                PlanField.spotH(best), false);
        return true;
    }

    public int scriptIndex() {
        return scriptIdx;
    }
}
