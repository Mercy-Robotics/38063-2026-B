package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerService;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScorer;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.plan.VolleyModel;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldView;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * The task-level AUTO sim (AUTONOMY.md 11 and 12.1; lane A): the robot's own {@link AutoDirector} (Mode 1 with the
 * planner on an inline {@link ComputeWorker}, or a Mode 2 {@link TaskScript}) decides; this class plays the truth.
 * <ul>
 *   <li>Drive legs take the planner's {@link DetourLegTimes} time times {@link Options#legScale} times a seeded factor
 *   (mean 1, sd {@link #LEG_NOISE_SD}, at least 0.9); the pose moves along the detour corners.</li>
 *   <li>Each ball hits at the truth's rate ({@link Options#truthHit}, by default the planner's) times the spot quality
 *   (times the on-the-move factor while driving); oracle shots always hit a good spot. The up CELL tips when its fill
 *   reaches its seeded threshold in the ramp; the tipping ball lands after the flight, and the robot's fire gate holds
 *   for the post-TIP dead time ({@link #tipDeadS}: the tag latency plus the robot's HIVE mid-tip window,
 *   {@code PlannerConfig.tipDeadS}, the one source the planner uses too); balls that land in it are lost, then the
 *   other CELL is up and empty. An audience TIP spills {@link TaskScorer#SPILL_SHARE} of its POLLEN to the
 *   audience-wall row, ready {@link TaskScorer#SPILL_READY_S} later.</li>
 *   <li>Sources: our GARDEN (4), the P6 donor's staged row (4), our two FLOWERs (4 each, pulled in the seeded pull
 *   time, {@link Options#truthPullS}), the spill row. Pick chances are the planner's rates.</li>
 *   <li>The world the director sees is perfect perception of those sources (the camera stand-in), the HIVE as the
 *   robot sees it (mid-tip from the tag latency after the tipping ball lands, the new up side only when the mid-tip
 *   window closes), and a fill belief updated per ball with the planner's hit rate and reset at each seen TIP (a
 *   stand-in for the robot's {@code HiveBelief}, not that class).</li>
 *   <li>Model mismatch: by default the truth is the planner's own model (hit rate, pull time, leg times, tip window);
 *   {@link Options#truthHit}, {@link Options#truthPullS}, {@link Options#legScale}, and {@link Options#truthTipWindowS}
 *   make the truth differ from what the planner believes.</li>
 *   <li>The G409 spill fall keep-out ({@link SpillFallZone}, AUTO-ROUTES.md 3): each TIP opens a fall window at the
 *   tipping ball's landing. With {@link Options#spillKeepOut} on, a move (leg, sweep, pull, lane) that would put the
 *   footprint inside the tipping CELL's keep-out during the window waits where the robot stands until the window ends
 *   (the sim knows the window from the tipping ball's release, as a planned TIP). Off, the robot drives through, as
 *   the record robot did. {@link AutoReferee} flags G409 either way.</li>
 *   <li>The end of AUTO: no release after the late-release time; the robot stops at 30.0 s.</li>
 * </ul>
 * {@link AutoReferee} scores. Deterministic per seed (a fixed clock for the worker). Desktop only.
 */
public final class AutoMatchSim {
    public static final double DT = 0.05;
    public static final double LEG_NOISE_SD = 0.05;
    public static final double PULL_NOISE_SD = 0.04;
    /** The executor's arrive hold at each leg end (s). */
    public static final double ARRIVE_HOLD_S = 0.10;

    /** One run's knobs. */
    public static final class Options {
        public long seed = 1;
        /** The sim's shot truth (and the planner's believed rate). */
        public double hit = 0.95;
        /** The oracle world: every ball from a good spot hits and every pickup takes every ball it reaches. */
        public boolean oracle;
        /** Mode 1 (planner) or Mode 2 (script). */
        public int mode = AutoDirector.MODE_PLANNER;
        public TaskScript script;
        /** The planner's pull time from the pre-dock (s); also the truth's unless {@link #truthPullS} is set. */
        public double pullS = 2.5;
        /** The truth's shot rate when it differs from the planner's {@link #hit} (NaN: the same). */
        public double truthHit = Double.NaN;
        /** The truth's pull time when it differs from the planner's {@link #pullS} (NaN: the same). */
        public double truthPullS = Double.NaN;
        /** The truth's drive legs and sweeps over the planner's times (1: the planner's model). */
        public double legScale = 1.0;
        /** The truth's HIVE mid-tip window (s) when it differs from the planner's (NaN: the same). */
        public double truthTipWindowS = Double.NaN;
        /** Keep a timeline of the run (allocates; the report). */
        public boolean timeline;
        /** Planner overrides (null: defaults with the hit rate and pull time above). */
        public PlannerConfig cfg;
        /** Honor the planner's G409 spill fall keep-out: moves into it wait out the fall window (off: drive
         *  through). */
        public boolean spillKeepOut;
    }

    /** One run's outcome. */
    public static final class Result {
        public int alliancePts;
        public int ourPts;
        public int tips;
        public int autoTips;
        public int lateTips;
        public boolean left;
        public boolean parked;
        /** When the robot came to rest on its park spot (s; NaN: never). */
        public double parkS = Double.NaN;
        public int g402;
        public int g407;
        public int g417;
        /** G409: moves inside a tipping CELL's fall keep-out during its fall window (the referee's count). */
        public int g409;
        /** Moves held for a fall window, and the time they waited (s). */
        public int fallHolds;
        public double fallWaitS;
        public int plansUsed;
        public int fallbacksUsed;
        public int tasks;
        public int pulls;
        public final List<String> timeline = new ArrayList<>();
    }

    private final Options o;
    private final PlannerConfig cfg;
    private final LegTimes legs = new DetourLegTimes(LegTimes.STRAIGHT);
    private final Random rng;
    private final ComputeWorker worker;
    private final AutoDirector director;
    private final AutoReferee ref;
    private final WorldSnapshot snap = new WorldSnapshot();
    private final VolleyModel vm = new VolleyModel();
    private final double[] pmfTmp = new double[VolleyModel.BINS];
    private final Task next = new Task();
    private final Result res = new Result();

    // ---- truth
    private double t;
    private double velX = Double.NaN;
    private double velY;
    private double velT;
    private double x;
    private double y;
    private double h;
    private int held;
    private boolean spun;
    private final int[] cellFill = new int[2];
    private final int[] cellPollen = new int[2];
    private final int[] thr = new int[2];
    private boolean upAud = true;
    private boolean firstTipDone;
    private double tipLandS = Double.NaN;
    private double tipCompleteS = Double.NaN;
    /** The last TIP's fall window (s) and its CELL. */
    private double fallW0 = Double.NaN;
    private double fallW1 = Double.NaN;
    private boolean fallAud;
    private int gardenLeft = 4;
    private int dropLeft = 4;
    private final int[] flowerLeft = {4, 4};
    private int wallRow;
    private double wallRowReadyS;
    // ---- belief (the world model stand-in)
    private final double[] belief = new double[VolleyModel.BINS];
    private boolean beliefUpAud = true;
    // ---- the running task
    private final Run run = new Run();
    private boolean running;

    public AutoMatchSim(Options opts) {
        this.o = opts;
        this.cfg = opts.cfg != null ? opts.cfg : new PlannerConfig.Builder().hitRate(opts.oracle ? 1.0 : opts.hit)
                .flowerPullS(opts.pullS).flowerPullAllowed(true).build();
        this.rng = new Random(opts.seed * 7919L + 17L);
        NanoSource fixed = () -> 0L;
        this.worker = ComputeWorker.inline(fixed);
        PlannerService planner = new PlannerService(worker, fixed, cfg, legs);
        this.director = new AutoDirector(planner, legs, cfg);
        this.ref = new AutoReferee(cfg.lateTipReleaseS);
        this.run.sim = this;
    }

    public PlannerConfig config() {
        return cfg;
    }

    /** The truth's post-TIP dead time: from the tipping ball's landing until the robot's fire gate opens (s). */
    public double tipDeadS() {
        return Double.isNaN(o.truthTipWindowS) ? cfg.tipDeadS() : PlannerConfig.TIP_SEEN_LATENCY_S + o.truthTipWindowS;
    }

    private double truthHit() {
        return Double.isNaN(o.truthHit) ? o.hit : o.truthHit;
    }

    private double truthPullS() {
        return Double.isNaN(o.truthPullS) ? o.pullS : o.truthPullS;
    }

    /** Runs the AUTO and the transition; returns the scored result. */
    public Result run() {
        int low = (int) StrictMath.round(cfg.rampLowThirds());
        int top = (int) StrictMath.round(cfg.thresholdThirds());
        thr[0] = low + 1 + rng.nextInt(Math.max(1, top - low));
        thr[1] = low + 1 + rng.nextInt(Math.max(1, top - low));
        cellFill[0] = 15; // the starting CELL: 3 NECTAR = 5 eq
        x = PlanField.START_X;
        y = PlanField.START_Y;
        h = PlanField.START_H;
        held = 4;
        VolleyModel.delta(belief, 15);
        ref.partnerParks(true);
        director.reset();
        director.select(o.mode, o.script);
        buildSnap();
        director.initPlan(snap);
        drain();
        t = 0.0;
        while (t < AutoReferee.AUTO_END_S - 1e-9) {
            decide();
            double tn = Math.min(t + DT, AutoReferee.AUTO_END_S);
            if (running && run.endT > t && run.endT < tn) {
                tn = run.endT;
            }
            advance(tn);
            int g409 = ref.g409();
            ref.pose(t, x, y, h);
            if (ref.g409() > g409) {
                log(String.format("%5.1f       G409: moved inside the %s CELL's fall keep-out at (%.2f, %.2f)", t,
                        fallAud ? "audience" : "rear", x, y));
            }
            if (running && run.done) {
                running = false;
                director.taskEnded(run.task, run.ok);
                log(String.format("%5.1f-%5.1f %-22s %s", run.t0, t, label(run.task), run.note));
            }
        }
        if (running) {
            log(String.format("%5.1f-%5.1f %-22s cut at the end of AUTO (%s)", run.t0, t, label(run.task), run.note));
        }
        ref.end(x, y);
        // the transition: a TIP in its swing completes
        truthTo(AutoReferee.TRANSITION_END_S);
        res.tips = ref.tips();
        res.autoTips = ref.autoTips();
        res.lateTips = ref.lateTips();
        res.left = ref.left();
        res.parked = ref.parked();
        res.ourPts = ref.ourPoints();
        res.alliancePts = ref.alliancePoints();
        res.g402 = ref.g402();
        res.g407 = ref.g407();
        res.g417 = ref.g417();
        res.g409 = ref.g409();
        res.plansUsed = director.plansUsed;
        res.fallbacksUsed = director.fallbacksUsed;
        return res;
    }

    private void decide() {
        for (int k = 0; k < 3; k++) {
            buildSnap();
            int d = director.update(snap, t, running, run.task, running ? run.distToGoal(t) : Double.NaN, next);
            if (d == AutoDirector.START) {
                if (running) {
                    log(String.format("%5.1f-%5.1f %-22s replaced (%s)", run.t0, t, label(run.task), run.note));
                }
                if (o.timeline && o.mode == AutoDirector.MODE_PLANNER && Boolean.getBoolean("autosim.plans")) {
                    org.firstinspires.ftc.teamcode.auto.plan.PlanResult pr = director.lastResult();
                    StringBuilder b = new StringBuilder(String.format("%5.1f       plan obj %.1f fb %s:", t,
                            pr.objective, director.lastFallback));
                    for (int i = 0; i < pr.sequenceLength; i++) {
                        b.append(' ').append(label(pr.sequence(i)));
                    }
                    log(b.toString());
                }
                startRun(next);
                drain();
                return;
            }
            boolean busy = worker.pending(ComputeWorker.Priority.PLAN);
            drain();
            if (d != AutoDirector.HOLD || running || !busy) {
                return;
            }
        }
    }

    private void drain() {
        for (int i = 0; i < 4096 && worker.pending(ComputeWorker.Priority.PLAN); i++) {
            worker.runInline(1);
        }
    }

    // ------------------------------------------------------------------------------------------------ the world

    private void buildSnap() {
        snap.clearToStart();
        snap.tS = t;
        snap.xM = x;
        snap.yM = y;
        snap.headingRad = h;
        if (!Double.isNaN(velX) && t > velT + 1e-9) {
            snap.vxMps = (x - velX) / (t - velT);
            snap.vyMps = (y - velY) / (t - velT);
        }
        if (Double.isNaN(velX) || t > velT + 1e-9) {
            velX = x;
            velY = y;
            velT = t;
        }
        snap.heldCount = held;
        snap.heldPollen = held;
        snap.countKnown = true;
        snap.spun = spun;
        snap.ourUpIsAudience = beliefUpAud;
        // the robot's view: the mid-tip window opens a tag latency after the tipping ball lands
        snap.midTip = !Double.isNaN(tipLandS) && t >= tipLandS + PlannerConfig.TIP_SEEN_LATENCY_S && t < tipCompleteS;
        System.arraycopy(belief, 0, snap.fillPmf, 0, VolleyModel.BINS);
        snap.partnerPreset = PartnerPreset.P6_DONOR.ordinal();
        for (int f = 0; f < 2; f++) {
            int w = f == 0 ? WorldView.FLOWER_OUR_WALL : WorldView.FLOWER_OUR_REAR;
            snap.flowerPollen[w] = flowerLeft[f];
            snap.flowerState[w] = flowerLeft[f] == 0 ? 2 : flowerLeft[f] < 4 ? 1 : 0;
        }
        for (int i = 0; i < gardenLeft; i++) {
            snap.addBall(0.15 + 0.1 * i, 0.05, WorldSnapshot.KIND_POLLEN, 1.0, WorldView.SOURCE_PRIOR_GARDEN);
        }
        double c = StrictMath.cos(cfg.p6RowHeadingRad);
        double s = StrictMath.sin(cfg.p6RowHeadingRad);
        for (int i = 0; i < dropLeft; i++) {
            snap.addBall(cfg.p6RowXM + c * Lanes.SPACING_M * i, cfg.p6RowYM + s * Lanes.SPACING_M * i,
                    WorldSnapshot.KIND_POLLEN, 1.0, WorldView.SOURCE_PRIOR_PARTNER_DROP);
        }
        if (wallRow > 0 && t >= wallRowReadyS) {
            for (int i = 0; i < wallRow; i++) {
                snap.addBall(PlanField.GARDEN_START_X + 0.1 + 0.15 * i, 0.06, WorldSnapshot.KIND_POLLEN, 1.0,
                        WorldView.SOURCE_PRIOR_SPILL);
            }
        }
        snap.summarize();
    }

    /** The truth's own events up to {@code tEnd}: a TIP completes (the up side flips, the spill rolls). */
    private void truthTo(double tEnd) {
        if (!Double.isNaN(tipCompleteS) && tipCompleteS <= tEnd) {
            int old = upAud ? 0 : 1;
            if (upAud) {
                int pollen = cellPollen[0];
                int spill = 0;
                for (int i = 0; i < pollen; i++) {
                    if (rng.nextDouble() < TaskScorer.SPILL_SHARE) {
                        spill++;
                    }
                }
                wallRow += spill;
                wallRowReadyS = tipCompleteS + TaskScorer.SPILL_READY_S;
            }
            cellFill[old] = 0;
            cellPollen[old] = 0;
            upAud = !upAud;
            int nu = upAud ? 0 : 1;
            cellFill[nu] = 0;
            cellPollen[nu] = 0;
            int low = (int) StrictMath.round(cfg.rampLowThirds());
            int top = (int) StrictMath.round(cfg.thresholdThirds());
            thr[nu] = low + 1 + rng.nextInt(Math.max(1, top - low));
            beliefUpAud = upAud;
            VolleyModel.delta(belief, 0);
            log(String.format("%5.1f       TIP %d complete (%s CELL now up)", tipCompleteS, ref.tips(),
                    upAud ? "audience" : "rear"));
            tipLandS = Double.NaN;
            tipCompleteS = Double.NaN;
            firstTipDone = true;
        }
    }

    /** A ball leaves at {@code r} from (px, py, ph). */
    private void release(double r, double px, double py, double ph, boolean onMove) {
        held--;
        spun = true;
        double land = r + cfg.flightS;
        double q = PlanField.shotQuality(px, py, ph, beliefUpAud);
        double p = o.oracle ? (q >= TaskScorer.MIN_QUALITY ? 1.0 : 0.0)
                : truthHit() * q * (onMove ? cfg.onMoveHitFactor : 1.0);
        boolean hit = rng.nextDouble() < p;
        // the believed fill: one ball at the planner's rate, no TIP seen
        vm.volley(belief, 1, 0, 1, cfg.pollenHit * q * (onMove ? cfg.onMoveHitFactor : 1.0), cfg.nectarHit, cfg, false,
                pmfTmp);
        System.arraycopy(pmfTmp, 0, belief, 0, VolleyModel.BINS);
        if (beliefUpAud != upAud) {
            ref.shotAtDownCell();
            run.missed++;
            return;
        }
        if (!Double.isNaN(tipLandS) && land >= tipLandS) {
            run.lost++;
            return; // the CELL is swinging
        }
        if (!hit) {
            run.missed++;
            return;
        }
        int up = upAud ? 0 : 1;
        cellFill[up] += 3;
        cellPollen[up]++;
        run.hits++;
        if (cellFill[up] >= thr[up] && Double.isNaN(tipLandS)) {
            tipLandS = land;
            tipCompleteS = land + tipDeadS();
            fallW0 = land;
            fallW1 = land + SpillFallZone.FALL_S;
            fallAud = upAud;
            ref.fallWindow(fallW0, fallW1, fallAud);
            ref.tip(r, tipCompleteS);
            log(String.format("%5.1f       TIP %d: tipping ball released (%s CELL)", r, ref.tips(),
                    upAud ? "audience" : "rear"));
        }
    }

    // ------------------------------------------------------------------------------------------------ tasks

    private void startRun(Task task) {
        Run r = run;
        r.reset(task, t, x, y, h);
        running = true;
        res.tasks++;
        double releaseCut = cfg.lateTipReleaseS;
        switch (task.kind) {
            case SHOOT: {
                int spot = task.targetId;
                int want = task.count > 0 ? Math.min(task.count, held) : held;
                r.want = want;
                if (held <= 0) {
                    r.finishAt(t + DT, false, "nothing held");
                    break;
                }
                double spin = spun ? t : t + cfg.spinupS;
                if (spot >= TaskScorer.SHOT_INTO_PARK) {
                    int k = spot - TaskScorer.SHOT_INTO_PARK;
                    double arrive = r.leg(t, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k), noise());
                    r.parkSpot = true;
                    r.fireFrom = spin;
                    r.fireUntil = arrive;
                    r.onMove = true;
                    r.endT = arrive + cfg.parkSettleS;
                } else if (spot == PlanField.SPOT_LA) {
                    double a0 = r.leg(t, PlanField.LA0_X, PlanField.LA0_Y, PlanField.spotH(spot), noise());
                    double len = PlanField.spotX(spot) - PlanField.LA0_X;
                    double laneT = Math.abs(len) / cfg.laneSweepMps;
                    a0 = fallHold(r, a0, laneT, PlanField.spotX(spot), PlanField.spotY(spot), PlanField.spotH(spot));
                    r.addPoint(a0 + laneT, PlanField.spotX(spot), PlanField.spotY(spot), PlanField.spotH(spot));
                    r.fireFrom = Math.max(a0, spin);
                    r.fireUntil = a0 + laneT;
                    r.onMove = true;
                    r.endT = a0 + laneT;
                } else {
                    double arrive = t;
                    if (spot != PlanField.SPOT_HERE && !Double.isNaN(task.xM)) {
                        arrive = r.leg(t, task.xM, task.yM, task.headingRad, noise()) + ARRIVE_HOLD_S;
                    }
                    r.fireFrom = Math.max(arrive + cfg.settleS, spin);
                    r.fireUntil = Double.POSITIVE_INFINITY;
                    r.endT = Double.NaN; // after the last ball
                }
                r.nextRelease = Math.min(r.fireFrom, releaseCut + 1.0);
                break;
            }
            case COLLECT_GARDEN:
            case COLLECT_LANE:
            case COLLECT_SPILL: {
                int id = task.kind == TaskKind.COLLECT_GARDEN ? Lanes.GARDEN
                        : task.kind == TaskKind.COLLECT_SPILL ? Lanes.WALL_ROW : task.targetId;
                double[] lane = new double[Lanes.OUT_LEN];
                if (!Lanes.lane(id, snap, cfg, lane) || held >= 4) {
                    r.finishAt(t + DT, false, "no lane");
                    break;
                }
                double a = r.leg(t, lane[Lanes.SX], lane[Lanes.SY], lane[Lanes.H], noise());
                if (id == Lanes.WALL_ROW) {
                    a = Math.max(a, wallRowReadyS);
                }
                double sweep = (id == Lanes.GARDEN ? cfg.gardenSweepS : lane[Lanes.LEN] / cfg.laneSweepMps) * noise();
                a = fallHold(r, a, sweep, lane[Lanes.EX], lane[Lanes.EY], lane[Lanes.H]);
                r.addPoint(a + sweep, lane[Lanes.EX], lane[Lanes.EY], lane[Lanes.H]);
                r.source = id;
                int n = id == Lanes.GARDEN ? gardenLeft : id == Lanes.PARTNER_DROP ? dropLeft : wallRow;
                r.pickN = n;
                r.pickRate = id == Lanes.WALL_ROW ? cfg.spillPick : id == Lanes.GARDEN ? cfg.gardenPick : cfg.lanePick;
                r.sweepFrom = a;
                r.sweepS = sweep;
                r.endT = a + sweep;
                break;
            }
            case FLOWER_PULL: {
                int f = task.targetId < 0 || task.targetId > 1 ? 0 : task.targetId;
                if (held > 0) {
                    ref.held(held + flowerLeft[f]); // a pull with balls aboard breaks G407
                }
                double a = r.leg(t, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f), noise()) + ARRIVE_HOLD_S;
                double pull = truthPullS() * Math.max(0.95, 1.0 + PULL_NOISE_SD * rng.nextGaussian());
                a = fallHold(r, a, pull, PlanField.dockX(f), PlanField.dockY(f), PlanField.dockH(f));
                r.addPoint(a + pull, PlanField.dockX(f), PlanField.dockY(f), PlanField.dockH(f));
                r.flower = f;
                r.endT = a + pull;
                break;
            }
            case PARK:
            case HIDE: {
                double a = r.leg(t, task.xM, task.yM, task.headingRad, noise()) + ARRIVE_HOLD_S;
                r.parkSpot = task.kind == TaskKind.PARK;
                r.parkAt = a;
                r.endT = a + cfg.parkSettleS;
                break;
            }
            case WAIT_FOR_TIP:
                r.waitTip = true;
                r.upAtStart = beliefUpAud;
                r.endT = t + (task.durationS > 0.0 ? task.durationS : cfg.tipConfirmS * 3.0);
                break;
            case YIELD:
            case RELOCALIZE:
            case SCAN:
                r.endT = t + (task.durationS > 0.0 ? task.durationS : cfg.yieldS);
                break;
            default:
                r.finishAt(t + DT, false, "not in this sim");
                break;
        }
        if (task.kind == TaskKind.SHOOT && Double.isNaN(r.endT)) {
            r.endT = Double.POSITIVE_INFINITY;
        }
    }

    /**
     * The G409 keep-out on a straight move from the run's last point to (ex, ey, eh) that would start at {@code tStart}
     * and take {@code durS}: with {@link Options#spillKeepOut} on, a move that overlaps the last fall window in time
     * and puts the footprint inside that CELL's keep-out waits where the robot stands until the window ends. Returns
     * the move's start time (a hold point is added when it waits).
     */
    double fallHold(Run r, double tStart, double durS, double ex, double ey, double eh) {
        return fallHoldPath(r, tStart, durS, 0, null, ex, ey, eh);
    }

    /** {@link #fallHold} through {@code nCorners} corners ({@code cs}: x, y pairs) before the end point. */
    double fallHoldPath(Run r, double tStart, double durS, int nCorners, double[] cs, double ex, double ey, double eh) {
        if (!o.spillKeepOut || Double.isNaN(fallW0) || tStart >= fallW1 - 1e-9 || tStart + durS <= fallW0 + 1e-9) {
            return tStart;
        }
        double ax = r.px[r.n - 1];
        double ay = r.py[r.n - 1];
        boolean enters = false;
        for (int i = 0; i <= nCorners && !enters; i++) {
            double bx = i < nCorners ? cs[2 * i] : ex;
            double by = i < nCorners ? cs[2 * i + 1] : ey;
            enters = SpillFallZone.pathEnters(fallAud, ax, ay, bx, by, eh);
            ax = bx;
            ay = by;
        }
        if (!enters) {
            return tStart;
        }
        double wait = fallW1 - tStart;
        r.addPoint(fallW1, r.px[r.n - 1], r.py[r.n - 1], r.ph[r.n - 1]);
        res.fallHolds++;
        res.fallWaitS += wait;
        log(String.format("%5.1f       G409 hold %.2f s (the %s CELL's fall window)", tStart, wait,
                fallAud ? "audience" : "rear"));
        return fallW1;
    }

    private double noise() {
        return o.legScale * Math.max(0.9, 1.0 + LEG_NOISE_SD * rng.nextGaussian());
    }

    /** Advances the truth and the running task to {@code tn}. */
    private void advance(double tn) {
        if (!running) {
            truthTo(tn);
            t = tn;
            return;
        }
        Run r = run;
        // shots, picks, pulls in time order
        while (!r.done) {
            double te = r.nextEvent();
            if (te > tn + 1e-9) {
                break;
            }
            truthTo(te);
            r.pose(te, this);
            r.handle(te, this);
        }
        truthTo(tn);
        if (!r.done && r.waitTip && beliefUpAud != r.upAtStart) {
            r.finishAt(tn, true, "TIP seen");
        }
        r.pose(Math.min(tn, r.lastPointT()), this);
        t = tn;
        if (r.done && r.endT > tn) {
            r.endT = tn;
        }
    }

    private void log(String line) {
        if (o.timeline) {
            res.timeline.add(line);
        }
    }

    private static String label(Task tk) {
        String s = tk.kind.name();
        if (tk.kind == TaskKind.SHOOT) {
            int sp = tk.targetId;
            s += " " + (sp >= TaskScorer.SHOT_INTO_PARK ? "into park " + (sp - TaskScorer.SHOT_INTO_PARK)
                    : sp == PlanField.SPOT_HERE ? "here" : PlanField.spotName(sp));
        } else if (tk.kind == TaskKind.FLOWER_PULL) {
            s += tk.targetId == 1 ? " rear" : " wall";
        } else if (tk.kind == TaskKind.COLLECT_LANE) {
            s += tk.targetId == Lanes.PARTNER_DROP ? " partner row" : " wall row";
        } else if (tk.kind == TaskKind.PARK) {
            s += " " + tk.targetId;
        }
        return s;
    }

    /** The running task's truth timeline (one per sim; reset per task). */
    static final class Run {
        static final int MAX_PTS = 10;
        AutoMatchSim sim;
        final Task task = new Task();
        double t0;
        final double[] pt = new double[MAX_PTS];
        final double[] px = new double[MAX_PTS];
        final double[] py = new double[MAX_PTS];
        final double[] ph = new double[MAX_PTS];
        int n;
        double endT;
        boolean done;
        boolean ok;
        String note = "";
        // shooting
        int want;
        int fired;
        int hits;
        int missed;
        int lost;
        double fireFrom;
        double fireUntil;
        double nextRelease = Double.POSITIVE_INFINITY;
        boolean onMove;
        // picking
        int source = -1;
        int pickN;
        int picked;
        int pickIdx;
        double pickRate;
        double sweepFrom;
        double sweepS;
        // pull, park, wait
        int flower = -1;
        boolean parkSpot;
        double parkAt = Double.NaN;
        boolean waitTip;
        boolean upAtStart;
        final double[] corners = new double[2 * DetourLegTimes.MAX_CORNERS];

        void reset(Task tk, double t, double x, double y, double h) {
            task.copyFrom(tk);
            t0 = t;
            n = 0;
            addPoint(t, x, y, h);
            endT = Double.NaN;
            done = false;
            ok = false;
            note = "";
            want = 0;
            fired = 0;
            hits = 0;
            missed = 0;
            lost = 0;
            fireFrom = Double.POSITIVE_INFINITY;
            fireUntil = Double.POSITIVE_INFINITY;
            nextRelease = Double.POSITIVE_INFINITY;
            onMove = false;
            source = -1;
            pickN = 0;
            picked = 0;
            pickIdx = 0;
            flower = -1;
            parkSpot = false;
            parkAt = Double.NaN;
            waitTip = false;
            upAtStart = false;
        }

        void addPoint(double t, double x, double y, double h) {
            if (n < MAX_PTS) {
                pt[n] = t;
                px[n] = x;
                py[n] = y;
                ph[n] = h;
                n++;
            }
        }

        double lastPointT() {
            return pt[n - 1];
        }

        /** A leg from the last point to (x, y, h) through the detour corners; returns the arrival time. */
        double leg(double tStart, double x, double y, double hh, double factor) {
            double fx = px[n - 1];
            double fy = py[n - 1];
            double fh = ph[n - 1];
            LegTimes legs = new DetourLegTimes(LegTimes.STRAIGHT);
            double total = legs.legTimeS(fx, fy, fh, x, y, hh, false) * factor;
            int c = DetourLegTimes.route(fx, fy, x, y, corners);
            if (sim != null) {
                tStart = sim.fallHoldPath(this, tStart, total, c, corners, x, y, hh);
            }
            double len = 0.0;
            double ax = fx;
            double ay = fy;
            for (int i = 0; i < c; i++) {
                len += StrictMath.hypot(corners[2 * i] - ax, corners[2 * i + 1] - ay);
                ax = corners[2 * i];
                ay = corners[2 * i + 1];
            }
            len += StrictMath.hypot(x - ax, y - ay);
            double tt = tStart;
            ax = fx;
            ay = fy;
            for (int i = 0; i < c; i++) {
                double d = StrictMath.hypot(corners[2 * i] - ax, corners[2 * i + 1] - ay);
                tt += len > 1e-9 ? total * d / len : 0.0;
                addPoint(tt, corners[2 * i], corners[2 * i + 1], hh);
                ax = corners[2 * i];
                ay = corners[2 * i + 1];
            }
            addPoint(tStart + total, x, y, hh);
            return tStart + total;
        }

        double distToGoal(double t) {
            if (t >= pt[n - 1]) {
                return Double.NaN;
            }
            double d = 0.0;
            for (int i = n - 1; i > 0 && pt[i] > t; i--) {
                d += StrictMath.hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
            }
            return d;
        }

        void finishAt(double t, boolean success, String why) {
            endT = t;
            done = true;
            ok = success;
            note = why;
        }

        double nextEvent() {
            double e = endT;
            if (task.kind == TaskKind.SHOOT && fired < want) {
                e = Math.min(e, nextRelease);
            }
            if (source >= 0 && pickIdx < pickN) {
                e = Math.min(e, sweepFrom + sweepS * (pickIdx + 0.5) / pickN);
            }
            if (!Double.isNaN(parkAt)) {
                e = Math.min(e, parkAt);
            }
            return e;
        }

        void pose(double t, AutoMatchSim sim) {
            if (t <= pt[0]) {
                sim.x = px[0];
                sim.y = py[0];
                sim.h = ph[0];
                return;
            }
            for (int i = 1; i < n; i++) {
                if (t <= pt[i]) {
                    double u = pt[i] > pt[i - 1] ? (t - pt[i - 1]) / (pt[i] - pt[i - 1]) : 1.0;
                    sim.x = px[i - 1] + u * (px[i] - px[i - 1]);
                    sim.y = py[i - 1] + u * (py[i] - py[i - 1]);
                    sim.h = u < 1.0 ? (onMove ? StrictMath.atan2(py[i] - py[i - 1], px[i] - px[i - 1]) : ph[i]) : ph[i];
                    return;
                }
            }
            sim.x = px[n - 1];
            sim.y = py[n - 1];
            sim.h = ph[n - 1];
        }

        void handle(double te, AutoMatchSim sim) {
            if (task.kind == TaskKind.SHOOT && fired < want && te >= nextRelease - 1e-9 && te < endT + 1e-9) {
                // the fire gate: never past the late-release time, never while the CELL swings
                if (te > sim.cfg.lateTipReleaseS + 1e-9 || te > fireUntil + 1e-9) {
                    want = fired;
                    if (Double.isInfinite(endT)) {
                        endT = te;
                    }
                    return;
                }
                if (!Double.isNaN(sim.tipLandS) && te >= sim.tipLandS && te < sim.tipCompleteS) {
                    nextRelease = sim.tipCompleteS;
                    return;
                }
                if (PlanField.shotQuality(sim.x, sim.y, sim.h, sim.beliefUpAud) < TaskScorer.MIN_QUALITY) {
                    // no shot from here at the up CELL (it flipped, or the lane left the cone): the gate refuses
                    if (onMove && te < fireUntil) {
                        nextRelease = te + DT;
                        return;
                    }
                    want = fired;
                    note = "fired " + fired + " hit " + hits + ", no shot at the up CELL from here";
                    if (Double.isInfinite(endT)) {
                        endT = te;
                    }
                    return;
                }
                sim.release(te, sim.x, sim.y, sim.h, onMove);
                fired++;
                if (sim.held <= 0) {
                    want = fired;
                }
                if (fired >= want) {
                    note = "fired " + fired + " hit " + hits + (lost > 0 ? " lost " + lost : "");
                    if (Double.isInfinite(endT)) {
                        endT = te + 0.05;
                    }
                } else {
                    nextRelease = te + sim.cfg.cadencePollenS;
                }
                return;
            }
            if (source >= 0 && pickIdx < pickN && te >= sweepFrom + sweepS * (pickIdx + 0.5) / pickN - 1e-9
                    && te < endT + 1e-9) {
                pickIdx++;
                if (sim.held < 4 && (sim.o.oracle || sim.rng.nextDouble() < pickRate)) {
                    sim.held++;
                    picked++;
                    if (source == Lanes.GARDEN) {
                        sim.gardenLeft--;
                    } else if (source == Lanes.PARTNER_DROP) {
                        sim.dropLeft--;
                    } else {
                        sim.wallRow--;
                    }
                    sim.ref.held(sim.held);
                }
                return;
            }
            if (!Double.isNaN(parkAt) && te >= parkAt - 1e-9) {
                parkAt = Double.NaN;
                if (parkSpot && Double.isNaN(sim.res.parkS)) {
                    sim.res.parkS = te;
                }
                return;
            }
            if (te >= endT - 1e-9) {
                if (flower >= 0) {
                    int f = flower;
                    int gain = Math.min(sim.flowerLeft[f], 4 - sim.held);
                    if (gain > 0 && !sim.o.oracle && sim.rng.nextDouble() > sim.cfg.flowerDrainAll) {
                        gain--;
                    }
                    sim.flowerLeft[f] -= gain;
                    sim.held += gain;
                    sim.res.pulls++;
                    finishAt(te, gain > 0, "pulled " + gain);
                    return;
                }
                if (task.kind == TaskKind.SHOOT) {
                    if (parkSpot && Double.isNaN(sim.res.parkS)) {
                        sim.res.parkS = te;
                    }
                    finishAt(te, fired > 0, note.isEmpty() ? "fired " + fired + " hit " + hits : note);
                    return;
                }
                if (source >= 0) {
                    finishAt(te, picked > 0, "picked " + picked + " of " + pickN);
                    return;
                }
                finishAt(te, true, task.kind == TaskKind.PARK ? "parked" : "done");
            }
        }
    }
}
