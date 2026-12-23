package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;

/**
 * Keeps the three shot surfaces in step with the live tuning. In practice a changed input posts one rebuild job, one
 * elevation row per chunk, which runs only while no AUTO or TeleOp is running and resumes at the next INIT. A finished
 * surface swaps in at a loop boundary through logged values, so a replay swaps on the same loop. Under MATCH_LOCK, or
 * when a rebuild cannot run, the committed surface stays and a WARNING shows; scoring stays on. Main thread only,
 * except {@link Job#runChunk}. Allocates only when it posts.
 */
public final class ShotSurfaceRebuild {
    /** Surface slots. */
    public static final int SLOT_POLLEN = 0;
    public static final int SLOT_NECTAR = 1;
    public static final int SLOT_LOB = 2;
    public static final int SLOTS = 3;

    public static final String NOT_APPLIED = "SHOT_TUNING_NOT_APPLIED";
    public static final String NOT_APPLIED_TEXT = "Saved shot tuning not applied: write it to code or clear it";
    /** Shown from the post to the swap. */
    public static final String REBUILDING = "SURFACE_REBUILDING";
    public static final String REBUILD_FAILED = "SHOT_SURFACE_REBUILD_FAILED";

    private static final int V = ShotSurfaceLoader.V_SIZE;

    public static int slotPiece(int slot) {
        return slot == SLOT_POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
    }

    public static SurfaceGrid slotGrid(int slot) {
        return slot == SLOT_LOB ? SurfaceGrid.lob() : SurfaceGrid.hive();
    }

    /** The live values the triggers compare, per piece, plus the event air. */
    public static final class Live {
        final double[] diameterM = new double[2];
        final double[] massKg = new double[2];
        final double[] cd = new double[2];
        final double[] clScale = new double[2];
        final double[] spinDecayTauS = new double[2];
        final double[] spinRatio = new double[2];
        AirSpec air;
        private double airElevationM = Double.NaN;
        private double airTempC = Double.NaN;
        private double airG = Double.NaN;

        /** Fills both pieces and the air from the loop's shot parameters. */
        public void fill(ShotParams p, LaunchModel launch) {
            for (int piece = 0; piece < 2; piece++) {
                diameterM[piece] = piece == ShotParams.POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M
                        : FieldConfig.PIECE_NECTAR_DIAMETER_M;
                massKg[piece] = p.massKg(piece);
                cd[piece] = p.cd(piece);
                clScale[piece] = p.clScale(piece);
                spinDecayTauS[piece] = p.spinDecayTauS;
                spinRatio[piece] = launch.spinRatio0(piece);
            }
            if (air == null || p.eventElevationM != airElevationM || p.eventTempC != airTempC || p.eventG != airG) {
                air = AirSpec.fromEvent(p.eventElevationM, p.eventTempC, p.eventG);
                airElevationM = p.eventElevationM;
                airTempC = p.eventTempC;
                airG = p.eventG;
            }
        }

        void values(int piece, double[] out) {
            out[ShotSurfaceLoader.V_DIAMETER] = diameterM[piece];
            out[ShotSurfaceLoader.V_MASS] = massKg[piece];
            out[ShotSurfaceLoader.V_CD] = cd[piece];
            out[ShotSurfaceLoader.V_CL_SCALE] = clScale[piece];
            out[ShotSurfaceLoader.V_SPIN_DECAY] = spinDecayTauS[piece];
            out[ShotSurfaceLoader.V_RHO] = air == null ? Double.NaN : air.rhoKgM3;
            out[ShotSurfaceLoader.V_G] = air == null ? Double.NaN : air.gMps2;
            out[ShotSurfaceLoader.V_SPIN_RATIO] = spinRatio[piece];
        }

        /** {@code like} gives the fields the triggers do not cover. */
        BallSpec ball(int piece, BallSpec like) {
            return new BallSpec(like.type, diameterM[piece], massKg[piece], like.inertiaFactor, cd[piece], clScale[piece],
                    spinDecayTauS[piece], like.massSdKg, like.diameterSdM);
        }
    }

    /** What outlives one OpMode: the unfinished job and its mailbox. */
    public static final class Carry {
        final Mailbox<Result> box = new Mailbox<>(Result::new);
        Job job;
        long nextSeq = 1;

        public int rowsDone() {
            Job j = job;
            return j == null ? 0 : j.rowsDoneVolatile;
        }
    }

    static final class Result {
        long jobSeq;
        int rowsDone;
        final ShotSurface[] surfaces = new ShotSurface[SLOTS];
    }

    /** The worker job: rebuilds the stale slots one row per chunk and publishes after each. */
    static final class Job implements ComputeWorker.Job {
        final long seq;
        final int slots;
        final int[] piece = new int[SLOTS];
        final SurfaceGrid[] grid = new SurfaceGrid[SLOTS];
        final BallSpec[] ball = new BallSpec[SLOTS];
        final AirSpec air;
        final double[] spinRatio = new double[SLOTS];
        final double stepS;
        /** The trigger values the job builds to. */
        final double[][] target = new double[SLOTS][V];
        private final Mailbox<Result> box;
        // worker side
        private final ShotSurfaceBuilder[] builders = new ShotSurfaceBuilder[SLOTS];
        private final ShotSurface[] finished = new ShotSurface[SLOTS];
        volatile int rowsDoneVolatile;
        volatile boolean allDone;

        Job(long seq, int slots, Mailbox<Result> box, AirSpec air, double stepS) {
            this.seq = seq;
            this.slots = slots;
            this.box = box;
            this.air = air;
            this.stepS = stepS;
        }

        @Override
        public boolean runChunk() {
            if (allDone) {
                return true;
            }
            for (int s = 0; s < SLOTS; s++) {
                if ((slots & (1 << s)) == 0 || finished[s] != null) {
                    continue;
                }
                if (builders[s] == null) {
                    builders[s] = new ShotSurfaceBuilder(piece[s], ball[s], air, spinRatio[s], grid[s], stepS);
                }
                builders[s].runRows(1);
                if (builders[s].done()) {
                    finished[s] = builders[s].finish();
                    builders[s] = null;
                }
                break;
            }
            boolean done = true;
            int rows = 0;
            for (int s = 0; s < SLOTS; s++) {
                if ((slots & (1 << s)) == 0) {
                    continue;
                }
                if (finished[s] != null) {
                    rows += grid[s].thetaCount;
                } else {
                    done = false;
                    if (builders[s] != null) {
                        rows += builders[s].rowsDone();
                    }
                }
            }
            rowsDoneVolatile = rows;
            Result r = box.writeSlot();
            r.jobSeq = seq;
            r.rowsDone = rows;
            for (int s = 0; s < SLOTS; s++) {
                r.surfaces[s] = finished[s];
            }
            box.publish();
            allDone = done;
            return done;
        }
    }

    private final Alerts alerts;
    private final ComputeWorker worker;
    private final boolean matchLock;
    private final double stepS;
    private final Carry carry;
    private final int notAppliedId;
    private final int rebuildingId;
    private final int failedId;
    /** The job that threw: not posted again until the live values move. */
    private Job failedJob;
    private long threwSeen;

    private final ShotSurface[] committed = new ShotSurface[SLOTS];
    private final ShotSurface[] current = new ShotSurface[SLOTS];
    private final ShotSurface[] ready = new ShotSurface[SLOTS];
    private final double[] ref = new double[V];
    private final double[] live = new double[V];
    private boolean rebuilding;
    private boolean warning;
    private int swappedSlot = -1;
    private long posts;
    private long swapMisses;
    private long jobSeqSeen;
    private int rowsSeen;

    /** {@code worker} null = no rebuilds; {@code carry} null = a new one. */
    public ShotSurfaceRebuild(Alerts alerts, ComputeWorker worker, boolean matchLock, double stepS, Carry carry) {
        this.alerts = alerts;
        this.worker = worker;
        this.matchLock = matchLock;
        this.stepS = stepS;
        this.carry = carry != null ? carry : new Carry();
        this.notAppliedId = alerts.register(NOT_APPLIED, Alerts.Level.WARNING);
        this.rebuildingId = alerts.register(REBUILDING, Alerts.Level.INFO);
        this.failedId = alerts.register(REBUILD_FAILED, Alerts.Level.WARNING);
        this.threwSeen = worker == null ? 0L : worker.threwCount(ComputeWorker.Priority.REBUILD);
    }

    /** The loaded asset, or null when it failed to load. INIT only. */
    public void setCommitted(int slot, ShotSurface s) {
        committed[slot] = s;
        current[slot] = s;
        ready[slot] = null;
    }

    /** The surface in use; null = MANUAL preset only. */
    public ShotSurface surface(int slot) {
        return current[slot];
    }

    public ShotSurface committed(int slot) {
        return committed[slot];
    }

    /** A practice rebuild is posted, paused, or not yet swapped in; auto-fire waits. */
    public boolean rebuilding() {
        return rebuilding;
    }

    /** The {@link #NOT_APPLIED} warning is up. */
    public boolean notApplied() {
        return warning;
    }

    /** Jobs posted since construction. */
    public long postCount() {
        return posts;
    }

    /** The slot swapped at this loop's boundary, or -1. */
    public int swappedSlot() {
        return swappedSlot;
    }

    /** Logged swaps with no matching surface; a replay with any is not exact. */
    public long swapMisses() {
        return swapMisses;
    }

    /** Live: takes the newest job progress and writes the surface to swap into the logged fields. */
    public void collect(WorkerInputs w) {
        w.surfaceSwapped = false;
        w.surfacePiece = -1;
        w.surfaceInputHash = 0L;
        w.surfaceContentCrc = 0;
        Job job = carry.job;
        if (carry.box.poll()) {
            Result r = carry.box.read();
            if (job != null && r.jobSeq == job.seq) {
                jobSeqSeen = r.jobSeq;
                rowsSeen = r.rowsDone;
                for (int s = 0; s < SLOTS; s++) {
                    ShotSurface f = r.surfaces[s];
                    if (f != null && f != current[s]) {
                        ready[s] = f;
                    }
                }
            }
        }
        w.surfaceJobSeq = jobSeqSeen;
        w.surfaceRowsDone = rowsSeen;
        for (int s = 0; s < SLOTS; s++) {
            ShotSurface f = ready[s];
            if (f != null) {
                w.surfaceSwapped = true;
                w.surfacePiece = f.piece();
                w.surfaceInputHash = f.inputHash();
                w.surfaceContentCrc = f.contentCrc();
                return;
            }
        }
    }

    /** Replay: a surface rebuilt from the logged input block, held until the logged swap. */
    public void provideReplaySurface(int slot, ShotSurface s) {
        ready[slot] = s;
    }

    /** Live and replay: swaps in the surface the logged fields name. */
    public void apply(WorkerInputs w) {
        swappedSlot = -1;
        if (!w.surfaceSwapped) {
            return;
        }
        for (int s = 0; s < SLOTS; s++) {
            ShotSurface f = ready[s];
            if (f != null && f.piece() == w.surfacePiece && f.inputHash() == w.surfaceInputHash
                    && f.contentCrc() == w.surfaceContentCrc) {
                current[s] = f;
                ready[s] = null;
                swappedSlot = s;
                return;
            }
        }
        swapMisses++;
    }

    /** After {@link #apply}: compares the live values with the surfaces in use, and posts, pauses, or drops the job. */
    public void update(boolean matchOpModeRunning, boolean rebuildEnabled, Live liveValues) {
        int stale = 0;
        boolean finite = true;
        for (int s = 0; s < SLOTS; s++) {
            ShotSurface c = current[s];
            if (c == null) {
                continue; // a failed load stays failed
            }
            liveValues.values(slotPiece(s), live);
            if (!allFinite(live)) {
                finite = false;
                continue;
            }
            ShotSurfaceLoader.values(c, ref);
            if (ShotSurfaceLoader.differ(ref, live)) {
                stale |= 1 << s;
            }
        }
        Job job = carry.job;
        if (worker != null && job != null) {
            long threw = worker.threwCount(ComputeWorker.Priority.REBUILD);
            if (threw != threwSeen) {
                threwSeen = threw;
                if (worker.lastOutcome(ComputeWorker.Priority.REBUILD) == ComputeWorker.Outcome.THREW) {
                    failedJob = job;
                    alerts.raise(failedId, worker.lastThrow());
                    dropJob();
                    job = null;
                }
            }
        }
        if (failedJob != null && !jobTargetsLive(failedJob, liveValues)) {
            failedJob = null;
            alerts.clear(failedId);
        }
        if (matchLock || !rebuildEnabled || !finite || worker == null || failedJob != null) {
            if (job != null) {
                dropJob();
            }
            setWarning(stale != 0 || !finite);
            setRebuilding(false);
            return;
        }
        setWarning(false);
        if (job != null && (stale == 0 || (stale & ~job.slots) != 0 || !jobTargetsLive(job, liveValues))) {
            // finished and swapped in, or the live values moved
            dropJob();
            job = null;
        }
        if (stale == 0) {
            setRebuilding(false);
            return;
        }
        if (job == null) {
            job = newJob(stale, liveValues);
        }
        setRebuilding(true);
        if (matchOpModeRunning) {
            if (worker.pending(ComputeWorker.Priority.REBUILD)) {
                worker.cancel(ComputeWorker.Priority.REBUILD); // START pauses; the job keeps its rows for the next INIT
            }
        } else if (!job.allDone && !worker.pending(ComputeWorker.Priority.REBUILD)) {
            worker.post(ComputeWorker.Priority.REBUILD, job, 0L);
        }
    }

    private Job newJob(int stale, Live liveValues) {
        Job job = new Job(carry.nextSeq++, stale, carry.box, liveValues.air, stepS);
        for (int s = 0; s < SLOTS; s++) {
            if ((stale & (1 << s)) == 0) {
                continue;
            }
            ShotSurface c = current[s];
            int piece = slotPiece(s);
            job.piece[s] = c.piece();
            job.grid[s] = c.grid();
            job.ball[s] = liveValues.ball(piece, c.ball());
            job.spinRatio[s] = liveValues.spinRatio[piece];
            liveValues.values(piece, job.target[s]);
        }
        carry.job = job;
        posts++;
        return job;
    }

    private boolean jobTargetsLive(Job job, Live liveValues) {
        for (int s = 0; s < SLOTS; s++) {
            if ((job.slots & (1 << s)) == 0) {
                continue;
            }
            liveValues.values(slotPiece(s), live);
            if (ShotSurfaceLoader.differ(job.target[s], live)) {
                return false;
            }
        }
        return true;
    }

    private void dropJob() {
        if (worker != null) {
            worker.cancel(ComputeWorker.Priority.REBUILD);
        }
        carry.job = null;
        for (int s = 0; s < SLOTS; s++) {
            ready[s] = null;
        }
    }

    private void setWarning(boolean on) {
        warning = on;
        if (on) {
            alerts.raise(notAppliedId, NOT_APPLIED_TEXT);
        } else {
            alerts.clear(notAppliedId);
        }
    }

    private void setRebuilding(boolean on) {
        rebuilding = on;
        alerts.set(rebuildingId, on);
    }

    private static boolean allFinite(double[] v) {
        for (double x : v) {
            if (Double.isNaN(x) || Double.isInfinite(x)) {
                return false;
            }
        }
        return true;
    }
}
