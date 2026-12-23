package org.firstinspires.ftc.teamcode.nav;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import com.kinetic.auto.KineticConstraints;
import com.kinetic.auto.KineticKeepOut;
import com.kinetic.auto.KineticPathfinder;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;

import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The live path service over Kinetic's pathfinder: plans around the HIVE frame and the request's robot circles. {@link
 * #request} and {@link #poll} run on the loop thread, allocation-free; the pathfinder runs only on the compute worker.
 * With no worker, or past the deadline, a request answers with the cached leg: the {@link Detour} route as straight
 * segments, refused only when every route crosses a robot circle. A live answer after the deadline still follows as
 * {@link PathResult#LATE}.
 * A robot circle that holds the start or the goal counts only out to just inside it: a robot beside us is no wall
 * around us.
 */
public final class PathService {
    /** Job slots: one running, one posted, one free. */
    static final int SLOTS = 3;
    /** The deadline before the cached leg answers (ms). */
    static final double DEFAULT_TIMEOUT_MS = 60.0;
    /** Kinetic's per-call limit on the worker (ns) [est]. */
    static final long JOB_LIMIT_NS = 500_000_000L;
    /** A replaced job that never started is free again after this (s). */
    static final double REUSE_AFTER_S = 1.0;

    private static final double HIVE_GROW_M = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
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
    /** Setup only: allocates the job slots. */
    public PathService() {
        double sideIn = 2.0 * StaticKeepOuts.HALF_SIDE_M / FieldFrames.M_PER_IN;
        KineticRobotConfig d = KineticRobotConfig.defaults();
        robot = new KineticRobotConfig(sideIn, sideIn, 0.0, "mecanum", d.trackWidthIn, d.wheelbaseIn,
                d.wheelDiameterIn, d.maxWheelSpeedIn, d.motorRpm, d.gearRatio, d.massLb, d.moiLbIn2, 0.0, 0.0, null);
        for (int i = 0; i < SLOTS; i++) {
            jobs[i] = new Job();
        }
    }

    /** The worker the jobs run on (null: every request answers with the cached leg). Setup only. */
    public void bindWorker(ComputeWorker w) {
        worker = w;
    }

    /** The match time (s), for the deadline. Call once per loop before {@link #poll}. */
    public void setNow(double tS) {
        nowS = tS;
    }

    /** Posts a plan for a copy of {@code req}. */
    public void request(PathRequest req) {
        pendingReq.copyFrom(req);
        pendingSeq = req.seq;
        pendingAnswered = false;
        requestedAtS = nowS;
        fallbackReady = false;
        Job j = worker != null ? freeJob() : null;
        if (j == null) {
            answerFromCache();
            return;
        }
        // This post replaces a job still waiting at PATH; that one is reused only once it surely never started.
        for (int i = 0; i < SLOTS; i++) {
            Job k = jobs[i];
            if (k != j && k.busy.get() && !k.started && Double.isNaN(k.replacedAtS)) {
                k.replacedAtS = nowS;
            }
        }
        j.req.copyFrom(req);
        j.nowS = nowS;
        j.started = false;
        j.replacedAtS = Double.NaN;
        j.busy.set(true);
        worker.post(ComputeWorker.Priority.PATH, j, JOB_LIMIT_NS);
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

    /** The cached leg for the pending request. */
    private void answerFromCache() {
        cacheLeg(pendingReq, nowS, cacheDetour, fallback);
        fallbackReady = true;
        pendingAnswered = true;
    }

    /** Copies the newest finished path into {@code out}; false when none is newer than the last poll. */
    public boolean poll(PathResult out) {
        // A live answer first; after the cached leg went out, a good one still follows as LATE.
        if (mailbox.poll()) {
            PathResult r = mailbox.read();
            if (r.seq == pendingSeq && r.seq != 0) {
                if (!pendingAnswered) {
                    out.copyFrom(r);
                    pendingAnswered = true;
                    fallbackReady = false;
                    return true;
                }
                if (r.valid && r.reason == PathResult.OK && !fallbackReady) {
                    out.copyFrom(r);
                    out.reason = PathResult.LATE;
                    return true;
                }
            }
        }
        if (!pendingAnswered && !Double.isNaN(requestedAtS)
                && (nowS - requestedAtS) * 1000.0 >= DEFAULT_TIMEOUT_MS) {
            answerFromCache();
        }
        if (fallbackReady) {
            fallbackReady = false;
            out.copyFrom(fallback);
            return true;
        }
        return false;
    }

    /** Kinetic, then the conversion and the sweep; the cached leg when that fails. */
    boolean plan(PathRequest req, double tS, PathResult out, Detour d) {
        out.clear();
        out.seq = req.seq;
        boolean threw = false;
        try {
            KineticPathfinder.Result r = KineticPathfinder.find(
                    FieldFrames.toInches(req.startXM), FieldFrames.toInches(req.startYM),
                    StrictMath.toDegrees(req.startHeadingRad),
                    FieldFrames.toInches(req.goalXM), FieldFrames.toInches(req.goalYM),
                    StrictMath.toDegrees(req.goalHeadingRad), project(req, tS), req.red ? "red" : "blue", false);
            if (r.ok() && KineticToPedro.convert(r.path.waypoints, out) > 0) {
                // The sweep uses the grown frame: the heading turns along the path, and the carrot cuts corners.
                double skip = StrictMath.hypot(req.startVxMps, req.startVyMps) * 0.2 + StaticKeepOuts.HALF_SIDE_M;
                if (KineticToPedro.sweepClear(out, HIVE_GROW_M, StaticKeepOuts.HALF_SIDE_M, skip)
                        && circlesClear(req, tS, out)) {
                    finish(req, out, PathResult.OK);
                    return true;
                }
            }
        } catch (RuntimeException ex) {
            threw = true;
        }
        cacheLeg(req, tS, d, out);
        if (!out.valid && threw) {
            out.reason = PathResult.THREW;
        }
        return out.valid;
    }

    /** The planning project: the static keep-outs plus the open robot circles (pedro frame, inches). */
    KineticProject project(PathRequest req, double tS) {
        List<KineticKeepOut> keep = new ArrayList<>(1 + PathRequest.MAX_OBSTACLES);
        double c = FieldFrames.toInches(FieldFrames.HALF_M);
        keep.add(KineticKeepOut.rect("hive", "HIVE frame", c, c,
                FieldFrames.toInches(2.0 * StaticKeepOuts.HIVE_HALF_X_M),
                FieldFrames.toInches(2.0 * StaticKeepOuts.HIVE_HALF_Y_M), 0.0,
                FieldFrames.toInches(StaticKeepOuts.HIVE_MARGIN_M)));
        int n = Math.min(req.obstacleCount, PathRequest.MAX_OBSTACLES);
        double inflate = KineticPathfinder.inflateIn(robot);
        for (int i = 0; i < n; i++) {
            if (!open(req, i, tS)) {
                continue;
            }
            // The radius already includes our size, and Kinetic inflates by our half diagonal again.
            double rIn = Math.max(1.0, FieldFrames.toInches(Math.min(req.obstacleR[i], roomM(req, i))) - inflate);
            keep.add(KineticKeepOut.circle("robot" + i, "Robot " + i, FieldFrames.toInches(req.obstacleX[i]),
                    FieldFrames.toInches(req.obstacleY[i]), rIn, 0.0));
        }
        return new KineticProject("pedro", KineticProject.DEFAULT_FIELD_PRESET, FieldFrames.SIZE_IN, 6, robot, true,
                KineticConstraints.defaults(), 1.0, "none", req.red ? "red" : "blue", KineticProject.Gains.defaults(),
                null, keep, 0.0, "warn", null);
    }

    /** The circle has not expired. */
    private static boolean open(PathRequest req, int i, double tS) {
        return req.obstacleR[i] > 0.0 && !(req.obstacleToS[i] < tS);
    }

    /** The largest radius circle {@code i} may have without holding the start or the goal (m). */
    private static double roomM(PathRequest req, int i) {
        return Math.min(
                StrictMath.hypot(req.startXM - req.obstacleX[i], req.startYM - req.obstacleY[i]),
                StrictMath.hypot(req.goalXM - req.obstacleX[i], req.goalYM - req.obstacleY[i])) - 0.0254;
    }

    /** The path keeps clear of every open circle (sampled). */
    private static boolean circlesClear(PathRequest req, double tS, PathResult r) {
        int n = Math.min(req.obstacleCount, PathRequest.MAX_OBSTACLES);
        for (int i = 0; i < n; i++) {
            if (!open(req, i, tS)) {
                continue;
            }
            double rr = Math.min(req.obstacleR[i] * 0.98, roomM(req, i));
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

    /** The cached leg into {@code out}. Allocation-free. */
    static void cacheLeg(PathRequest req, double tS, Detour d, PathResult out) {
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
        d.plan(req.startXM, req.startYM, req.goalXM, req.goalYM, HIVE_GROW_M);
        d.useCircles(0);
        KineticToPedro.fromDetour(d, req.startXM, req.startYM, out);
        if (out.valid && !d.circlesClear()) {
            out.valid = false;
        } else if (out.valid) {
            finish(req, out, PathResult.FROM_CACHE);
        }
    }

    private static void finish(PathRequest req, PathResult out, int reason) {
        out.reason = reason;
        out.endHeadingRad = req.goalHeadingRad;
        if (!(out.lengthM > 0.0)) {
            out.lengthM = KineticToPedro.lengthM(out);
        }
        out.durationS = out.lengthM / 1.4 + 0.35;
        KineticToPedro.seedStart(out, req.startVxMps, req.startVyMps, out.durationS);
    }

    /** One posted plan with its own copies; publishes to the mailbox (worker thread). */
    private final class Job implements ComputeWorker.Job {
        final PathRequest req = new PathRequest();
        final PathResult result = new PathResult();
        final Detour detour = new Detour();
        /** Posted or running (cleared by the worker when the chunk ends). */
        final AtomicBoolean busy = new AtomicBoolean();
        volatile boolean started;
        /** When a newer post replaced this job while it waited (main thread only; NaN: not replaced). */
        double replacedAtS = Double.NaN;
        double nowS;

        @Override
        public boolean runChunk() {
            started = true;
            try {
                plan(req, nowS, result, detour);
                mailbox.writeSlot().copyFrom(result);
                mailbox.publish();
            } finally {
                busy.set(false);
            }
            return true;
        }
    }
}
