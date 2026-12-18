package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The element-aware AUTO's decisions (AUTO-PLANNER.md 2, 8.7, 9, 12.2; AUTONOMY.md 6): which task runs next, in Mode 1
 * (the planner) or Mode 2 (a {@link TaskScript}). The robot's AUTO request source and the desktop task sim both drive
 * it, so the benchmark runs the same decision code as the robot. Main thread only; bounded work per call; zero
 * allocation after construction.
 * <ul>
 *   <li><b>Predictive post:</b> when a task starts, the state expected at its end is posted, so the next plan is
 *   usually ready when the task ends. It is used only when the real end state matches the projection (held count, up
 *   side, pose within {@code stalePoseM}, time within {@link #STALE_TIME_S}); otherwise the real state is posted.</li>
 *   <li><b>Fallback:</b> no usable plan within {@code planTimeoutMs} (match time): the {@link PlannerFallback} rules
 *   answer at once.</li>
 *   <li><b>Re-plans:</b> {@link ReplanTriggers} while a task runs; a fresh plan whose first task differs from the running
 *   one replaces it (the commitment bonus keeps a running task unless the gain is real).</li>
 *   <li><b>Park guard:</b> {@link ParkGuard} preempts in both modes; once parked, nothing more runs.</li>
 *   <li><b>Mode 2 reflexes:</b> a SHOOT goes to the nearest spot of the actual up CELL; a step that cannot run is
 *   skipped; a FLOWER pull with balls aboard shoots them first.</li>
 * </ul>
 */
public final class AutoDirector {
    public static final int KEEP = 0;
    public static final int START = 1;
    public static final int HOLD = 2;
    public static final int MODE_PLANNER = 1;
    public static final int MODE_SCRIPT = 2;
    /** A projection older or younger than this (s) is stale. */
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
    private int scriptIdx;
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
    private double startX;
    private double startY;
    private boolean leftStart;
    private boolean initPosted;
    // ---- for logging
    /** The last started task came from the rule fallback. */
    public boolean lastFallback;
    /** The last re-plan reason ({@link ReplanTriggers} code). */
    public int lastReason;
    /** The last plan's node count, objective, and compute time. */
    public int lastNodes;
    public double lastObjective;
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

    public TimingModel timing() {
        return timing;
    }

    /** Mode 1 (planner) or Mode 2 (the script; null keeps Mode 1). */
    public void select(int m, TaskScript s) {
        mode = m == MODE_SCRIPT && s != null ? MODE_SCRIPT : MODE_PLANNER;
        script = s;
    }

    public int mode() {
        return mode;
    }

    public TaskScript script() {
        return script;
    }

    /** INIT: forget the last match. */
    public void reset() {
        scriptIdx = 0;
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

    /** INIT: plans from the start snapshot once (the plan is ready at START when nothing moved). */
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

    /** Bookkeeping when a task ends (the owner calls it once per ended task). */
    public void taskEnded(Task t, boolean succeeded) {
        if (!succeeded) {
            return;
        }
        switch (t.kind) {
            case FLOWER_PULL:
                pullsDone++;
                break;
            case COLLECT_LANE:
                if (t.targetId == Lanes.PARTNER_DROP) {
                    dropRowTaken = true;
                }
                break;
            case COLLECT_GARDEN:
                gardenTaken = true;
                break;
            case PARK:
                parkedDone = true;
                break;
            case SHOOT:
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

    /** The scorer bound to the last snapshot (the executor's lane geometry and the guard read it). */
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
     * One decision. {@code running}: a task is running ({@code current}); {@code distToGoalM}: its leg's distance to
     * goal (NaN when none). Returns {@link #KEEP} (let it run), {@link #START} ({@code out} holds the task to start, the
     * running one, if any, is replaced), or {@link #HOLD} (nothing to run: stand still).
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
        if (auto && !parking && ParkGuard.due(scorer, tS, snap.xM, snap.yM, snap.headingRad)) {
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
        lastObjective = result.objective;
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
                waitingActual = false;
            } else {
                actual.copyFrom(result);
                haveActual = true;
                waitingActual = false;
            }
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
        actualSnap.projected = false;
        actualSeq = actualSnap.seq;
        planner.post(actualSnap, actualSnap.horizon);
        triggers.posted(snap, tS);
        postedAtS = tS;
    }

    /** A task starts: post the state expected at its end (Mode 1). */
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
        if (proj.flower[0] <= 0.0) {
            projSnap.flowerState[0] = 2;
        }
        if (proj.flower[1] <= 0.0) {
            projSnap.flowerState[1] = 2;
        }
        projSnap.pullsDone = proj.pullsDone;
        projSnap.dropRowTaken = dropRowTaken || t.kind == TaskKind.COLLECT_LANE && t.targetId == Lanes.PARTNER_DROP;
        projSnap.gardenTaken = gardenTaken || t.kind == TaskKind.COLLECT_GARDEN;
        projSnap.leftStart = proj.leftStart;
        projSnap.spun = proj.spun;
        projSnap.commitKind = -1;
        projSnap.commitTarget = -1;
        projSnap.projected = true;
        projectedSeq = projSnap.seq;
        planner.post(projSnap, projSnap.horizon);
        triggers.posted(snap, tS); // the triggers watch for news against the real state at the task's start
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

    // ------------------------------------------------------------------------------------------------ Mode 2

    private int scriptStep(WorldSnapshot snap, double tS, Task out) {
        node.fromSnapshot(snap, cfg);
        while (script != null && scriptIdx < script.length()) {
            script.step(scriptIdx, out);
            if (out.kind == TaskKind.FLOWER_PULL && node.held() > 0) {
                // a pull with balls aboard would break G407: shoot them first, then the pull
                if (nearestShot(snap, out)) {
                    finishScript(out);
                    return START;
                }
            }
            scriptIdx++;
            if (out.kind == TaskKind.SHOOT && out.targetId < TaskScorer.SHOT_INTO_PARK) {
                if (node.held() == 0) {
                    continue;
                }
                int s = out.targetId;
                if (s >= 0 && PlanField.spotAudience(s) != upAfterTip(snap)) {
                    int count = out.count; // a fire-all step stays fire-all
                    nearestShot(snap, out); // the reflex: the actual up CELL
                    out.count = count;
                }
            }
            if (out.kind == TaskKind.PARK) {
                parking = true;
                finishScript(out);
                return START;
            }
            if (scorer.apply(node, out, proj, null, false) == TaskScorer.INFEASIBLE) {
                continue;
            }
            finishScript(out);
            return START;
        }
        // the script ran out: park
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

    /**
     * The CELL a shot can score in next: the up CELL, or while a TIP is under way ({@code midTip}) the other one, which
     * is up once the TIP completes (as {@code PlanNode} sees it). Without this a script step ending in a TIP's swing
     * would be sent to the old CELL and refused there.
     */
    private static boolean upAfterTip(WorldSnapshot snap) {
        return snap.midTip ? !snap.ourUpIsAudience : snap.ourUpIsAudience;
    }

    /** The SHOOT spot of the actual up CELL (after a TIP under way) whose leg is shortest (into {@code out}). */
    private boolean nearestShot(WorldSnapshot snap, Task out) {
        int best = -1;
        double bestT = Double.MAX_VALUE;
        boolean up = upAfterTip(snap);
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

    /** The last plan that arrived (logging and the sim's report; overwritten by the next poll). */
    public PlanResult lastResult() {
        return result;
    }

    /** The current script step index (logging). */
    public int scriptIndex() {
        return scriptIdx;
    }
}
