package org.firstinspires.ftc.teamcode.nav;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import com.kinetic.auto.KineticConstraints;
import com.kinetic.auto.KineticKeepOut;
import com.kinetic.auto.KineticPathfinder;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The live path service (AUTONOMY.md 7; AUTO-PLANNER.md 10.2): {@link PathPlanner} over Kinetic's
 * {@code KineticPathfinder.find} on a copy of the static project (the HIVE frame as a rectangle keep-out with
 * {@code Avoid.HIVE_MARGIN_M}, the AUTO center line as an auto-only keep-out) plus one {@code KineticKeepOut.circle}
 * per request obstacle whose window is open. Kinetic plans, Queen Bee picks, Pedro (or the TeleOp follower) follows.
 * <ul>
 *   <li><b>The one pathfinder rule:</b> {@link #request} copies the request into a free job slot and posts it on the
 *   compute worker's PATH priority ({@link #bindWorker}); the job publishes through a {@link Mailbox}. While RUNNING the
 *   pathfinder never runs on the loop thread: with no worker bound, a request answers at once with the cached leg.</li>
 *   <li><b>Deadline:</b> a request with no answer after {@code Nav.PATH_TIMEOUT_MS} of match time ({@link #setNow})
 *   answers with the cached leg ({@link PathResult#FROM_CACHE}); the live answer, when it comes, follows as
 *   {@link PathResult#LATE}.</li>
 *   <li><b>The cached leg</b> is the {@link Detour} route around the HIVE frame (the leg library's shape) and the open
 *   obstacle circles, as straight cubic segments; it is refused ({@link PathResult#NO_PATH}) only when every route
 *   crosses a circle. A circle that holds the start or the goal counts only out to just inside it, here and in the
 *   Kinetic project (a robot beside us is no wall around us).</li>
 *   <li><b>Final-curve check:</b> every live path is swept with our footprint against the HIVE frame and the walls
 *   ({@link KineticToPedro#sweepClear}); a failed sweep falls back to the cached leg.</li>
 * </ul>
 * The loop-thread calls ({@link #request}, {@link #poll}, {@link #setNow}) allocate nothing; the job allocates inside
 * the pathfinder's allowance (Kinetic's grid, request G21), on the worker. One instance per robot.
 */
public final class PathService implements PathPlanner {
    /** Job slots: one running, one posted, one free. */
    static final int SLOTS = 3;
    /** Default deadline (ms) when the view lacks {@code Nav.PATH_TIMEOUT_MS}. */
    static final double DEFAULT_TIMEOUT_MS = 60.0;
    /** Kinetic's per-call limit on the worker (ns; the worker marks a longer chunk OVER_TIME) [est]. */
    static final long JOB_LIMIT_NS = 500_000_000L;
    /** A replaced job that never started is free again after this (s of match time). */
    static final double REUSE_AFTER_S = 1.0;

    private final TuningView view;
    private final int slotTimeout;
    private final int slotMargin;
    private final KineticRobotConfig robot;
    private final Mailbox<PathResult> mailbox = new Mailbox<>(PathResult::new);
    private final Job[] jobs = new Job[SLOTS];
    private final PathResult fallback = new PathResult();
    private final PathRequest pendingReq = new PathRequest();
    private final Detour cacheDetour = new Detour();
    private ComputeWorker worker;
    private double nowS;
    private double requestedAtS = Double.NaN;
    private long pendingSeq;
    private boolean pendingAnswered = true;
    private boolean fallbackReady;
    private long requests;
    private long timeouts;
    private long liveAnswers;
    private long cacheAnswers;

    /** {@code view}: the tuning view (null: the defaults). Setup only (allocates the job slots). */
    public PathService(TuningView view) {
        this.view = view;
        slotTimeout = view == null ? -1 : view.slotOf("Nav.PATH_TIMEOUT_MS", 0);
        slotMargin = view == null ? -1 : view.slotOf("Avoid.HIVE_MARGIN_M", 0);
        double sideIn = 2.0 * StaticKeepOuts.HALF_SIDE_M / FieldFrames.M_PER_IN;
        KineticRobotConfig d = KineticRobotConfig.defaults();
        robot = new KineticRobotConfig(sideIn, sideIn, 0.0, "mecanum", d.trackWidthIn, d.wheelbaseIn,
                d.wheelDiameterIn, d.maxWheelSpeedIn, d.motorRpm, d.gearRatio, d.massLb, d.moiLbIn2, 0.0, 0.0, null);
        for (int i = 0; i < SLOTS; i++) {
            jobs[i] = new Job();
        }
    }

    /** The compute worker the jobs run on (null: none; every request answers with the cached leg). Setup only. */
    public void bindWorker(ComputeWorker w) {
        worker = w;
    }

    public ComputeWorker worker() {
        return worker;
    }

    /** The loop's match time (s), for the deadline. Call once per loop before {@link #poll}. */
    public void setNow(double tS) {
        nowS = tS;
    }

    private double tuned(int s, double fallbackValue) {
        return s >= 0 ? view.getDouble(s) : fallbackValue;
    }

    private double hiveMarginM() {
        return tuned(slotMargin, StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
    }

    @Override
    public void request(PathRequest req) {
        requests++;
        pendingReq.copyFrom(req);
        pendingSeq = req.seq;
        pendingAnswered = false;
        requestedAtS = nowS;
        fallbackReady = false;
        ComputeWorker w = worker;
        Job j = w != null ? freeJob() : null;
        if (j == null) {
            answerFromCache();
            return;
        }
        // a job still waiting at PATH is replaced by this post; it is reused only once it surely never started
        for (int i = 0; i < SLOTS; i++) {
            Job k = jobs[i];
            if (k != j && k.busy.get() && !k.started && Double.isNaN(k.replacedAtS)) {
                k.replacedAtS = nowS;
            }
        }
        j.req.copyFrom(req);
        j.nowS = nowS;
        j.marginM = hiveMarginM();
        j.started = false;
        j.replacedAtS = Double.NaN;
        j.busy.set(true);
        w.post(ComputeWorker.Priority.PATH, j, JOB_LIMIT_NS);
    }

    private Job freeJob() {
        for (int i = 0; i < SLOTS; i++) {
            Job k = jobs[i];
            if (!k.busy.get()) {
                return k;
            }
            if (!k.started && !Double.isNaN(k.replacedAtS) && nowS - k.replacedAtS > REUSE_AFTER_S) {
                k.busy.set(false);
                return k;
            }
        }
        return null;
    }

    /** The cached leg for the pending request, on the loop thread (allocation-free). */
    private void answerFromCache() {
        cacheLeg(pendingReq, nowS, StaticKeepOuts.hiveGrowM(hiveMarginM()), cacheDetour, fallback);
        fallback.seq = pendingSeq;
        if (fallback.valid) {
            fallback.reason = PathResult.FROM_CACHE;
        }
        fallbackReady = true;
        pendingAnswered = true;
        cacheAnswers++;
    }

    @Override
    public boolean poll(PathResult out) {
        // a live answer first; after the cached leg went out for its sequence, a good one still follows as LATE
        if (mailbox.poll()) {
            PathResult r = mailbox.read();
            if (r.seq == pendingSeq && r.seq != 0) {
                if (!pendingAnswered) {
                    out.copyFrom(r);
                    pendingAnswered = true;
                    fallbackReady = false;
                    liveAnswers++;
                    return true;
                }
                if (r.valid && r.reason == PathResult.OK && !fallbackReady) {
                    out.copyFrom(r);
                    out.reason = PathResult.LATE;
                    liveAnswers++;
                    return true;
                }
            }
        }
        if (!pendingAnswered && !Double.isNaN(requestedAtS)
                && (nowS - requestedAtS) * 1000.0 >= tuned(slotTimeout, DEFAULT_TIMEOUT_MS)) {
            timeouts++;
            answerFromCache();
        }
        if (fallbackReady) {
            fallbackReady = false;
            out.copyFrom(fallback);
            return true;
        }
        return false;
    }

    @Override
    public boolean planNow(PathRequest req, PathResult out) {
        return plan(req, nowS, hiveMarginM(), out, new KineticToPedro(), new Detour());
    }

    /** The live plan (worker or INIT): Kinetic, then the conversion and the sweep; the cached leg when that fails. */
    private boolean plan(PathRequest req, double tS, double marginM, PathResult out, KineticToPedro conv, Detour d) {
        out.clear();
        out.seq = req.seq;
        double grow = StaticKeepOuts.hiveGrowM(marginM);
        try {
            KineticProject p = project(req, tS, marginM);
            String alliance = req.red ? "red" : "blue";
            KineticPathfinder.Result r = KineticPathfinder.find(
                    FieldFrames.toInches(req.startXM), FieldFrames.toInches(req.startYM),
                    StrictMath.toDegrees(req.startHeadingRad),
                    FieldFrames.toInches(req.goalXM), FieldFrames.toInches(req.goalYM),
                    StrictMath.toDegrees(req.goalHeadingRad), p, alliance, req.autoPeriod);
            if (r.ok() && conv.convert(r.path.waypoints, out) > 0) {
                // the sweep uses the grown frame (half diagonal plus margin): the path's heading turns along it, and the
                // follower's carrot cuts corners; a Kinetic path that clips it gives way to the exact cached leg
                double skip = StrictMath.hypot(req.startVxMps, req.startVyMps) * 0.2 + StaticKeepOuts.HALF_SIDE_M;
                if (KineticToPedro.sweepClear(out, grow, StaticKeepOuts.HALF_SIDE_M, skip) && circlesClear(req, tS, out)) {
                    finish(req, out, PathResult.OK);
                    return true;
                }
            }
        } catch (RuntimeException ex) {
            out.clear();
            out.seq = req.seq;
            out.reason = PathResult.THREW;
        }
        int reason = out.reason;
        cacheLeg(req, tS, grow, d, out);
        out.seq = req.seq;
        if (out.valid) {
            out.reason = PathResult.FROM_CACHE;
        } else if (reason == PathResult.THREW) {
            out.reason = PathResult.THREW;
        }
        return out.valid;
    }

    /** The planning project: the static keep-outs plus the open obstacle circles (pedro frame, inches). */
    KineticProject project(PathRequest req, double tS, double marginM) {
        List<KineticKeepOut> keep = new ArrayList<>(2 + PathRequest.MAX_OBSTACLES);
        double c = FieldFrames.toInches(FieldFrames.HALF_M);
        keep.add(KineticKeepOut.rect("hive", "HIVE frame", c, c, FieldFrames.toInches(2.0 * StaticKeepOuts.HIVE_HALF_X_M),
                FieldFrames.toInches(2.0 * StaticKeepOuts.HIVE_HALF_Y_M), 0.0, FieldFrames.toInches(marginM)));
        if (req.autoPeriod) {
            // G402: the center line (half an inch each side) as an auto-only strip; the inflation keeps us off it
            keep.add(new KineticKeepOut("center", "Center line", KineticKeepOut.RECT, c, c, 1.0,
                    FieldFrames.SIZE_IN, 0.0, Double.NaN, null, 0.0, "both", true, true, null, null));
        }
        int n = Math.min(req.obstacleCount, PathRequest.MAX_OBSTACLES);
        double inflate = KineticPathfinder.inflateIn(robot);
        for (int i = 0; i < n; i++) {
            if (!open(req, i, tS)) {
                continue;
            }
            // the request's radius already includes our size; Kinetic inflates by our half diagonal again. A circle
            // that holds the start or the goal shrinks to just exclude it (a robot beside us is no wall around us)
            double rM = Math.min(req.obstacleR[i], Math.min(
                    StrictMath.hypot(req.startXM - req.obstacleX[i], req.startYM - req.obstacleY[i]),
                    StrictMath.hypot(req.goalXM - req.obstacleX[i], req.goalYM - req.obstacleY[i])) - 0.0254);
            double rIn = Math.max(1.0, FieldFrames.toInches(rM) - inflate);
            keep.add(KineticKeepOut.circle("robot" + i, "Robot " + i, FieldFrames.toInches(req.obstacleX[i]),
                    FieldFrames.toInches(req.obstacleY[i]), rIn, 0.0));
        }
        return new KineticProject("pedro", KineticProject.DEFAULT_FIELD_PRESET, FieldFrames.SIZE_IN, 6, robot, true,
                KineticConstraints.defaults(), 1.0, "none", req.red ? "red" : "blue", KineticProject.Gains.defaults(),
                null, keep, 0.0, "warn", null);
    }

    /** The obstacle's window is open now or later (a circle that already expired is ignored). */
    static boolean open(PathRequest req, int i, double tS) {
        return req.obstacleR[i] > 0.0 && !(req.obstacleToS[i] < tS);
    }

    /** The converted path keeps clear of every open circle (sampled). */
    private static boolean circlesClear(PathRequest req, double tS, PathResult r) {
        int n = Math.min(req.obstacleCount, PathRequest.MAX_OBSTACLES);
        for (int i = 0; i < n; i++) {
            if (!open(req, i, tS)) {
                continue;
            }
            // as in the project: a circle holding the start or the goal counts only out to just inside it
            double rr = Math.min(req.obstacleR[i] * 0.98, Math.min(
                    StrictMath.hypot(req.startXM - req.obstacleX[i], req.startYM - req.obstacleY[i]),
                    StrictMath.hypot(req.goalXM - req.obstacleX[i], req.goalYM - req.obstacleY[i])) - 0.0254);
            if (!(rr > 0.0)) {
                continue;
            }
            for (int s = 0; s < r.segmentCount; s++) {
                for (int k = 1; k <= KineticToPedro.SAMPLES; k++) {
                    double t = (double) k / KineticToPedro.SAMPLES;
                    double d = StrictMath.hypot(KineticToPedro.x(r, s, t) - req.obstacleX[i],
                            KineticToPedro.y(r, s, t) - req.obstacleY[i]);
                    if (d < rr) {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    /**
     * The cached leg into {@code out}: the HIVE detour around the open circles too (three corners the long way round
     * when the short way is blocked), refused when every route crosses a circle. Allocation-free.
     */
    static void cacheLeg(PathRequest req, double tS, double grow, Detour d, PathResult out) {
        out.clear();
        out.seq = req.seq;
        int n = 0;
        for (int i = 0; i < Math.min(req.obstacleCount, PathRequest.MAX_OBSTACLES) && n < Detour.MAX_CIRCLES; i++) {
            if (open(req, i, tS)) {
                d.circleX[n] = req.obstacleX[i];
                d.circleY[n] = req.obstacleY[i];
                d.circleR[n] = req.obstacleR[i];
                n++;
            }
        }
        d.useCircles(n);
        d.plan(req.startXM, req.startYM, req.goalXM, req.goalYM, grow);
        d.useCircles(0);
        KineticToPedro.fromDetour(d, req.startXM, req.startYM, out);
        if (out.valid && !d.circlesClear()) {
            out.valid = false;
            out.reason = PathResult.NO_PATH;
            return;
        }
        if (out.valid) {
            finish(req, out, PathResult.FROM_CACHE);
        }
    }

    private static void finish(PathRequest req, PathResult out, int reason) {
        out.valid = true;
        out.reason = reason;
        out.endHeadingRad = req.goalHeadingRad;
        if (!(out.lengthM > 0.0)) {
            out.lengthM = KineticToPedro.lengthM(out);
        }
        out.durationS = out.lengthM / 1.4 + 0.35;
        KineticToPedro.seedStart(out, req.startVxMps, req.startVyMps, out.durationS);
    }

    /** One posted plan: its own copies, its own converter; publishes to the mailbox (worker thread). */
    private final class Job implements ComputeWorker.Job {
        final PathRequest req = new PathRequest();
        final PathResult result = new PathResult();
        final KineticToPedro conv = new KineticToPedro();
        final Detour detour = new Detour();
        /** Posted or running (cleared by the worker when the chunk ends). */
        final AtomicBoolean busy = new AtomicBoolean();
        volatile boolean started;
        /** Match time this job was replaced by a newer post while waiting (main thread only; NaN: not replaced). */
        double replacedAtS = Double.NaN;
        double nowS;
        double marginM;

        @Override
        public boolean runChunk() {
            started = true;
            try {
                plan(req, nowS, marginM, result, conv, detour);
                PathResult slot = mailbox.writeSlot();
                slot.copyFrom(result);
                mailbox.publish();
            } finally {
                busy.set(false);
            }
            return true;
        }
    }

    // ------------------------------------------------------------------------------------------------ counters

    public long requests() {
        return requests;
    }

    /** Requests answered by the cached leg after the deadline. */
    public long timeouts() {
        return timeouts;
    }

    public long liveAnswers() {
        return liveAnswers;
    }

    public long cacheAnswers() {
        return cacheAnswers;
    }

    /** A request is waiting for its answer. */
    public boolean waiting() {
        return !pendingAnswered;
    }
}
