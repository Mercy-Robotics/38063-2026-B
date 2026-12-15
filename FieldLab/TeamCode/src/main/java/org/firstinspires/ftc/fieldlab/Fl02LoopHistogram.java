package org.firstinspires.ftc.fieldlab;

import com.kinetic.Kinetic;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.shared.bench.K5PlannerSearch;
import org.firstinspires.ftc.shared.bench.Kernel;
import org.firstinspires.ftc.shared.bench.PathfinderKernel;
import org.firstinspires.ftc.shared.bench.TxMix;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;

import java.io.File;
import java.util.Locale;

/**
 * FL-02 Loop Histogram (Stand-back, robot on blocks; TEST-PLAN.md 8.4 FL-02, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 3.5).
 * One run = one mix and one variant, picked in INIT with the D-pad (up and down: EMPTY, QUIET, BUSY; left: laptop,
 * right: competition). The loop runs exactly the {@link TxMix} ops (QUIET and BUSY turn the wheels slowly through
 * the guard's clamp) for 2 minutes (EMPTY) or 10 minutes (QUIET, BUSY), with Driver Station telemetry at 5 Hz. In BUSY a
 * Limelight poller runs at the camera's frame rate and a worker thread runs K5 every 0.5 s and K7 (the pathfinder)
 * every 2 s. Every loop's period and the ART GC deltas are recorded; the header names the thread priorities and CPU
 * groups. Variant {@code competition} turns Kinetic competition mode on for the run (and clears this code's request at
 * the end); {@code laptop} expects the Kinetic laptop connected.
 */
@TeleOp(name = "FL-02 Loop Histogram", group = "FieldLab")
public class Fl02LoopHistogram extends FieldLabOpMode {
    static final double EMPTY_S = 120.0;
    static final double MIX_S = 600.0;
    static final double PLAN_PERIOD_S = 0.5;
    static final double PATH_PERIOD_S = 2.0;
    /** The Limelight frame rate when its status does not say [est]. */
    static final double DEFAULT_FPS = 50.0;
    static final int CAPACITY = 200_000;

    private final TxMix[] mixes = TxMix.all();
    private final String[] variants = {Loop.LAPTOP, Loop.COMPETITION};
    private int mixPick = 1;
    private int variantPick;
    private TxMix mix;
    private String variant;
    private MixRunner runner;
    private CardFile file;
    private LoopRecorder rec;
    private long mixLoop;
    private boolean recording;
    private boolean finished;
    private String result = "";
    private int mainTid = -1;

    private volatile boolean sideRun;
    private Thread worker;
    private Thread poller;
    private volatile int workerTid = -1;
    private volatile long planNs;
    private volatile long pathNs;
    private volatile long planSeq;
    private volatile long pathSeq;
    private long seenPlan;
    private long seenPath;
    private volatile long polledFrames;

    @Override
    protected String card() {
        return "FL-02 Loop Histogram";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.STAND_BACK;
    }

    @Override
    protected FieldLabGuard.Place place() {
        return FieldLabGuard.Place.BLOCKS;
    }

    @Override
    protected int keys() {
        return FieldLabGuard.DPAD;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onInitLoop() {
        if (guard.pressed(FieldLabGuard.DPAD_UP)) {
            mixPick = (mixPick + mixes.length - 1) % mixes.length;
        }
        if (guard.pressed(FieldLabGuard.DPAD_DOWN)) {
            mixPick = (mixPick + 1) % mixes.length;
        }
        if (guard.pressed(FieldLabGuard.DPAD_LEFT)) {
            variantPick = 0; // laptop: an explicit pick, so a double press never mislabels the run
        }
        if (guard.pressed(FieldLabGuard.DPAD_RIGHT)) {
            variantPick = 1; // competition
        }
    }

    @Override
    protected void onStart() {
        mix = mixes[mixPick];
        variant = variants[variantPick];
        // Competition mode during the countdown, so the Kinetic server has stopped before the first timed loop.
        Kinetic.competitionMode(Loop.COMPETITION.equals(variant));
        runner = new MixRunner(dev, guard, false);
        file = CardFile.open(CardFormat.FL02, CAPACITY).hub(dev.firmwareLine());
        rec = new LoopRecorder(file.rows(), mix.name(), variant);
        screen.file(file.name());
    }

    @Override
    protected void onLoop(long nowNs) {
        if (finished || !guard.running()) {
            return;
        }
        if (!recording) {
            recording = true;
            mainTid = ThreadFacts.myTid();
            if (mix.sideThreads()) {
                startSideThreads();
            }
        }
        long w = 0L;
        long p = 0L;
        if (planSeq != seenPlan) {
            seenPlan = planSeq;
            w = planNs;
        }
        if (pathSeq != seenPath) {
            seenPath = pathSeq;
            p = pathNs;
        }
        rec.record(nowNs, w, p);
        runner.run(mix, mixLoop++);
        double limit = mix == TxMix.EMPTY ? EMPTY_S : MIX_S;
        if (rec.elapsedS(nowNs) >= limit) {
            finish(CardFormat.H_END_DONE);
        }
    }

    private void finish(String how) {
        if (finished || file == null) {
            return;
        }
        finished = true;
        stopSideThreads();
        dev.zeroAll();
        file.put(Loop.MAIN_CGROUP, ThreadFacts.cgroup(mainTid));
        file.put(Loop.WORKER_CGROUP, workerTid < 0 ? "none" : ThreadFacts.cgroup(workerTid));
        file.put(Loop.MAIN_PRIORITY, ThreadFacts.priority(mainTid, null));
        file.put(Loop.WORKER_PRIORITY, workerTid < 0 ? "none" : ThreadFacts.priority(workerTid, worker));
        file.put("kineticConnected", Boolean.toString(Kinetic.isDashboardConnected()));
        file.put("competitionMode", Boolean.toString(Kinetic.isCompetitionMode()));
        file.put(CardFormat.H_MISSING, runner == null ? "" : runner.missing());
        file.put(CardFormat.H_SKIPPED_OPS, runner == null ? "0" : Long.toString(runner.skipped()));
        file.put("pollerFrames", Long.toString(polledFrames));
        file.put(CardFormat.H_END, how);
        try {
            File out = file.write(mix.name() + "/" + variant);
            result = "Wrote " + out.getName() + " (" + rec.loops() + " loops, " + how + ")";
            screen.file(out.getName());
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
        if (Loop.COMPETITION.equals(variant)) {
            Kinetic.competitionMode(false); // only this code's own request; a flag file keeps it on
        }
    }

    private void startSideThreads() {
        sideRun = true;
        worker = new Thread(this::workerLoop, "FlWorker");
        worker.setDaemon(true);
        worker.setPriority(Thread.NORM_PRIORITY - 1);
        worker.start();
        if (dev.limelight != null) {
            poller = new Thread(this::pollerLoop, "FlLimelightPoller");
            poller.setDaemon(true);
            poller.start();
        }
    }

    private void stopSideThreads() {
        sideRun = false;
        try {
            if (worker != null) {
                worker.join(3_000L);
            }
            if (poller != null) {
                poller.join(1_000L);
                try {
                    dev.limelight.stop(); // the poller started it
                } catch (Exception e) {
                    // A camera that stopped answering: nothing to stop.
                }
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** K5 every 0.5 s and K7 every 2 s (TEST-PLAN.md 8.4 FL-02), timed one call each. */
    private void workerLoop() {
        workerTid = ThreadFacts.myTid();
        Kernel plan = new K5PlannerSearch();
        Kernel path = PathfinderKernel.find();
        plan.setup();
        path.setup();
        long start = System.nanoTime();
        long nextPlan = start;
        long nextPath = start;
        int i = 0;
        while (sideRun) {
            long now = System.nanoTime();
            if (now - nextPlan >= 0) {
                long t0 = System.nanoTime();
                plan.call(i % plan.callsPerRun());
                planNs = System.nanoTime() - t0;
                planSeq = planSeq + 1;
                nextPlan += (long) (PLAN_PERIOD_S * 1e9);
            }
            if (now - nextPath >= 0) {
                long t0 = System.nanoTime();
                path.call(i % path.callsPerRun());
                pathNs = System.nanoTime() - t0;
                pathSeq = pathSeq + 1;
                nextPath += (long) (PATH_PERIOD_S * 1e9);
            }
            i++;
            sleepMs(5);
        }
    }

    /** Polls the Limelight at its frame rate (not a fixed 100 Hz; TEST-PLAN.md 8.4 FL-02). */
    private void pollerLoop() {
        double fps = DEFAULT_FPS;
        try {
            dev.limelight.start();
            LLStatus s = dev.limelight.getStatus();
            if (s != null && s.getFps() > 1.0) {
                fps = s.getFps();
            }
        } catch (Exception e) {
            // Keep the default rate.
        }
        long periodMs = Math.max(1L, Math.round(1000.0 / fps));
        double last = Double.NaN;
        while (sideRun) {
            try {
                com.qualcomm.hardware.limelightvision.LLResult r = dev.limelight.getLatestResult();
                if (r != null && r.getTimestamp() != last) {
                    last = r.getTimestamp();
                    polledFrames = polledFrames + 1;
                }
            } catch (Exception e) {
                // A camera that stopped answering: the header's frame count shows it.
            }
            sleepMs(periodMs);
        }
    }

    private static void sleepMs(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    @Override
    protected void onGuardStop() {
        if (recording) {
            finish("stopped: " + guard.stopReason());
        }
    }

    @Override
    protected void onStop() {
        if (recording) {
            finish("stopped by the Driver Station");
        } else if (variant != null && Loop.COMPETITION.equals(variant)) {
            Kinetic.competitionMode(false);
        }
    }

    @Override
    protected void onScreen() {
        TxMix m = started() ? mix : mixes[mixPick];
        String v = started() ? variant : variants[variantPick];
        screen.line("Mix (D-pad up/down): " + m.name() + "   Variant (D-pad left laptop, right competition): " + v);
        screen.line("Kinetic laptop connected: " + Kinetic.isDashboardConnected()
                + (Loop.LAPTOP.equals(v) ? " (laptop variant: connect it)" : " (competition variant: disconnect it)"));
        if (m.sideThreads()) {
            screen.line("BUSY: the Limelight must be on and plugged in" + (dev.limelight == null ? " (NOT FOUND)" : ""));
        }
        if (recording) {
            double limit = mix == TxMix.EMPTY ? EMPTY_S : MIX_S;
            screen.step(mix.name() + " / " + variant);
            screen.progress(String.format(Locale.US, "%.0f of %.0f s, %d loops", rec.elapsedS(System.nanoTime()), limit,
                    rec.loops()));
        } else {
            screen.step(started() ? "waiting for the countdown" : "INIT: pick the mix and variant, A, then START");
        }
        if (!result.isEmpty()) {
            screen.line(result);
        }
    }
}
