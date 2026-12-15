package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;

/**
 * The one rebuild rule (ARCHITECTURE.md 9.3, SHOT-PHYSICS.md 8.2 and 13, TEST-PLAN.md 3.7), for the three surfaces
 * (POLLEN and NECTAR into the HIVE, the NECTAR lob into the FLOWER):
 * <ul>
 *   <li>The committed surface always loads and is used until a rebuilt one is swapped in; a rebuild is never a required
 *   INIT step.</li>
 *   <li>Only the rebuild triggers count ({@link ShotSurfaceLoader#triggers}: Cd, clScale, spin decay, mass, diameter,
 *   the event air, and a spin-ratio change over 0.003, which is how spinEta and eta0 reach the surface). Efficiencies,
 *   offsets, and trims act after the lookup and never rebuild.</li>
 *   <li>Practice (no {@code MATCH_LOCK}): a trigger posts one rebuild job to the {@link ComputeWorker} at the lowest
 *   priority, one elevation row per chunk, only while no AUTO or TeleOp OpMode is RUNNING (the INIT wait, or
 *   {@code QbShotCalibration}). START cancels it and the old surface stays in use; the job keeps its finished rows (in
 *   the {@link Carry}), and the next INIT resumes from the first unfinished row. {@link #rebuilding()} (the
 *   {@code SURFACE_REBUILDING} fire reason; auto-fire waits) is true from the post to the last swap.</li>
 *   <li>The swap happens only at a loop boundary and is a logged input: {@link #collect} (step 3) takes a finished
 *   surface from the {@link Mailbox} and writes its identity into {@link WorkerInputs}; {@link #apply} swaps it from
 *   those logged values, so replay (which never runs the worker) swaps on the same loop with a surface rebuilt from the
 *   logged input block ({@link #provideReplaySurface}).</li>
 *   <li>{@code MATCH_LOCK} (injected): never a rebuild. A mismatch is the WARNING "Saved shot tuning not applied: write it
 *   to code or clear it"; the committed surface is used and scoring stays on ({@link #rebuilding()} false). Never FATAL.
 *   The same WARNING shows in practice when {@code SURFACE_REBUILD_ENABLED} is off, a live value is not finite, there is
 *   no worker (null: no practice rebuild), or the rebuild job threw (the alert {@code SHOT_SURFACE_REBUILD_FAILED}
 *   carries the throw; the job is not posted again until the live values move).</li>
 * </ul>
 * Main-thread object; the worker side is the private job. {@link #collect}, {@link #apply}, and {@link #update}
 * allocate nothing on a loop without a new post (a post allocates the job, and the worker allocates the builders).
 */
public final class ShotSurfaceRebuild {
    /** Surface slots. */
    public static final int SLOT_POLLEN = 0;
    public static final int SLOT_NECTAR = 1;
    public static final int SLOT_LOB = 2;
    public static final int SLOTS = 3;

    /** The WARNING of ARCHITECTURE.md 9.3 and its text. */
    public static final String NOT_APPLIED = "SHOT_TUNING_NOT_APPLIED";
    public static final String NOT_APPLIED_TEXT = "Saved shot tuning not applied: write it to code or clear it";
    /** INFO while a practice rebuild runs (post to swap). */
    public static final String REBUILDING = "SURFACE_REBUILDING";
    /** WARNING: the rebuild job threw; the committed (or last swapped) surface stays in use. */
    public static final String REBUILD_FAILED = "SHOT_SURFACE_REBUILD_FAILED";

    private static final int V = ShotSurfaceLoader.V_SIZE;

    /** The piece a slot flies. */
    public static int slotPiece(int slot) {
        return slot == SLOT_POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
    }

    /** The grid a slot uses (the committed one). */
    public static SurfaceGrid slotGrid(int slot) {
        return slot == SLOT_LOB ? SurfaceGrid.lob() : SurfaceGrid.hive();
    }

    // ------------------------------------------------------------------------------------------------------ live

    /**
     * The live trigger values, per piece and the event air; filled once per loop from the tuning view by
     * {@link #fill(ShotParams, LaunchModel)} (allocation-free unless the event air changed) or set directly (tests).
     */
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

        /** Sets one piece from a ball and its nominal spin ratio. */
        public Live set(int piece, BallSpec b, double spinRatio0) {
            diameterM[piece] = b.diameterM;
            massKg[piece] = b.massKg;
            cd[piece] = b.cd;
            clScale[piece] = b.clScale;
            spinDecayTauS[piece] = b.spinDecayTauS;
            spinRatio[piece] = spinRatio0;
            return this;
        }

        public Live setAir(AirSpec a) {
            air = a;
            airElevationM = a.elevationM;
            airTempC = a.tempC;
            airG = a.gMps2;
            return this;
        }

        /** Fills both pieces and the air from the loop's shot parameters (the step-3 tuning view). */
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

        /** The live ball of a piece; the fields the triggers do not cover come from {@code like}. */
        BallSpec ball(int piece, BallSpec like) {
            return new BallSpec(like.type, diameterM[piece], massKg[piece], like.inertiaFactor, cd[piece], clScale[piece],
                    spinDecayTauS[piece], like.massSdKg, like.diameterSdM);
        }
    }

    // ----------------------------------------------------------------------------------------------- carry and job

    /**
     * What outlives one OpMode: the unfinished job (its finished rows) and its mailbox. The caller keeps one per robot
     * process (a static in the OpMode base) so the next INIT resumes; stop the old worker (it finishes its chunk) before
     * a new OpMode posts the carried job again.
     */
    public static final class Carry {
        final Mailbox<Result> box = new Mailbox<>(Result::new);
        Job job;
        long nextSeq = 1;

        /** Rows done in the carried job (0 = none). */
        public int rowsDone() {
            Job j = job;
            return j == null ? 0 : j.rowsDoneVolatile;
        }

        public boolean hasJob() {
            return job != null;
        }
    }

    /** One mailbox slot: the job's progress and the surfaces it has finished so far. */
    static final class Result {
        long jobSeq;
        int rowsDone;
        final ShotSurface[] surfaces = new ShotSurface[SLOTS];
    }

    /** The worker job: rebuilds the stale slots one elevation row per chunk; publishes after every chunk. */
    static final class Job implements ComputeWorker.Job {
        final long seq;
        final int slots;
        final int[] piece = new int[SLOTS];
        final SurfaceGrid[] grid = new SurfaceGrid[SLOTS];
        final BallSpec[] ball = new BallSpec[SLOTS];
        final AirSpec air;
        final double[] spinRatio = new double[SLOTS];
        final double stepS;
        /** The trigger values the job builds to (main thread compares the live values with them). */
        final double[][] target = new double[SLOTS][V];
        private final Mailbox<Result> box;
        // Worker side.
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

        /** Total rows of the job. */
        int rowsTotal() {
            int n = 0;
            for (int s = 0; s < SLOTS; s++) {
                if ((slots & (1 << s)) != 0) {
                    n += grid[s].thetaCount;
                }
            }
            return n;
        }
    }

    // ----------------------------------------------------------------------------------------------- main thread

    private final Alerts alerts;
    private final ComputeWorker worker;
    private final boolean matchLock;
    private final double stepS;
    private final Carry carry;
    private final int notAppliedId;
    private final int rebuildingId;
    private final int failedId;
    /** The job that threw (kept for its targets: not posted again until the live values move), or null. */
    private Job failedJob;
    private long threwSeen;

    private final ShotSurface[] committed = new ShotSurface[SLOTS];
    private final ShotSurface[] current = new ShotSurface[SLOTS];
    private final ShotSurface[] ready = new ShotSurface[SLOTS];
    private final double[] ref = new double[V];
    private final double[] live = new double[V];
    private final int[] lastTriggers = new int[SLOTS];
    private boolean rebuilding;
    private boolean warning;
    private int swappedSlot = -1;
    private long posts;
    private long swaps;
    private long swapMisses;
    private long jobSeqSeen;
    private int rowsSeen;

    /**
     * @param matchLock {@code QbConfig.MATCH_LOCK}, injected so both branches are tested
     * @param worker    the rebuild worker, or null for none (no practice rebuild; the WARNING shows on a mismatch)
     * @param stepS     the practice rebuild's RK4 step (SHOT-PHYSICS.md 8.2 allows 4 ms on the hub; ShotStep uses 2 ms on
     *                  both, the only step that has passed the accuracy gate)
     * @param carry     the process-wide carry (null = a fresh one, no resume across OpModes)
     */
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

    /** Sets a slot's committed surface (the loaded asset; null when it failed to load). INIT only. */
    public void setCommitted(int slot, ShotSurface s) {
        committed[slot] = s;
        current[slot] = s;
        ready[slot] = null;
    }

    /** The surface in use for a slot (null = none: MANUAL preset only). */
    public ShotSurface surface(int slot) {
        return current[slot];
    }

    public ShotSurface committed(int slot) {
        return committed[slot];
    }

    /** {@code SURFACE_REBUILDING}: a practice rebuild is posted, paused, or not yet swapped in. */
    public boolean rebuilding() {
        return rebuilding;
    }

    /** The "Saved shot tuning not applied" WARNING is up. */
    public boolean notApplied() {
        return warning;
    }

    /** The slot swapped at this loop's boundary (-1 = none). */
    public int swappedSlot() {
        return swappedSlot;
    }

    /** The triggers that differed at the last {@link #update} for a slot. */
    public int lastTriggers(int slot) {
        return lastTriggers[slot];
    }

    public long postCount() {
        return posts;
    }

    public long swapCount() {
        return swaps;
    }

    /** Logged swaps with no matching surface (replay without the rebuilt surface: "surface not bit-identical"). */
    public long swapMisses() {
        return swapMisses;
    }

    public boolean matchLock() {
        return matchLock;
    }

    public Carry carry() {
        return carry;
    }

    /**
     * One loop at step 3: {@link #collect}, {@link #apply}, then {@link #update}.
     *
     * @param matchOpModeRunning an AUTO or TeleOp OpMode is RUNNING (false in INIT and in {@code QbShotCalibration})
     * @param rebuildEnabled     {@code Shot.SURFACE_REBUILD_ENABLED} from the tuning view
     */
    public void step(boolean matchOpModeRunning, boolean rebuildEnabled, Live liveValues, WorkerInputs w) {
        collect(w);
        apply(w);
        update(matchOpModeRunning, rebuildEnabled, liveValues);
    }

    /**
     * Live robot and sim, step 3: takes the newest job progress from the mailbox and writes the surface fields of
     * {@code w} (the logged input), at most one swap per loop. Replay skips this and feeds the logged fields.
     */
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

    /** Every loop, live and replay: swaps the surface the logged fields name, at this loop boundary. */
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
                swaps++;
                return;
            }
        }
        swapMisses++;
    }

    /**
     * The policy, every loop after {@link #apply}: compares the live values with the surfaces in use, then warns, posts,
     * cancels, or resumes by the one rebuild rule.
     */
    public void update(boolean matchOpModeRunning, boolean rebuildEnabled, Live liveValues) {
        int stale = 0;
        boolean finite = true;
        for (int s = 0; s < SLOTS; s++) {
            lastTriggers[s] = 0;
            ShotSurface c = current[s];
            if (c == null) {
                continue; // a failed load stays failed (G20): no surface, no rebuild
            }
            liveValues.values(slotPiece(s), live);
            if (!allFinite(live)) {
                finite = false;
                continue;
            }
            ShotSurfaceLoader.values(c, ref);
            int t = ShotSurfaceLoader.triggers(ref, live);
            lastTriggers[s] = t;
            if (t != 0) {
                stale |= 1 << s;
            }
        }
        Job job = carry.job;
        if (worker != null && job != null) {
            long threw = worker.threwCount(ComputeWorker.Priority.REBUILD);
            if (threw != threwSeen) {
                threwSeen = threw;
                if (worker.lastOutcome(ComputeWorker.Priority.REBUILD) == ComputeWorker.Outcome.THREW) {
                    failedJob = job; // keep its targets; the committed (or last swapped) surface stays
                    alerts.raise(failedId, worker.lastThrow());
                    dropJob();
                    job = null;
                }
            }
        }
        if (failedJob != null && !jobTargetsLive(failedJob, liveValues)) {
            failedJob = null; // the live values moved: a new job may try again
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
            // Finished and all swapped in, the live values went back, or they moved again: a new job (or none).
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
                worker.cancel(ComputeWorker.Priority.REBUILD); // START cancels; the job keeps its rows for next INIT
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
            if (ShotSurfaceLoader.triggers(job.target[s], live) != 0) {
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
