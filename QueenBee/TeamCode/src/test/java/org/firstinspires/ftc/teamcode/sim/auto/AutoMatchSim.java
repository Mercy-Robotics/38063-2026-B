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
 * The task-level AUTO sim: the robot's own {@link AutoDirector} decides, and this class plays the truth. By default the
 * truth is the planner's own model (leg times, hit rate, pull time, tip window); {@link Options} can make it differ.
 * The world that the director sees is perfect perception of the sources, the HIVE after the tag latency, and a fill
 * belief updated per ball. {@link AutoReferee} scores. Deterministic per seed.
 */
public final class AutoMatchSim {
    public static final double DT = 0.05;
    public static final double LEG_NOISE_SD = 0.05;
    public static final double PULL_NOISE_SD = 0.04;
    /** The executor's arrive hold at each leg end (s). */
    public static final double ARRIVE_HOLD_S = 0.10;

    public static final class Options {
        public long seed = 1;
        /** The planner's hit rate; also the truth's unless {@link #truthHit} is set. */
        public double hit = 0.95;
        /** The oracle world: every ball from a good spot hits and every pickup takes every ball it reaches. */
        public boolean oracle;
        public int mode = AutoDirector.MODE_PLANNER;
        public TaskScript script;
        /** The planner's pull time from the pre-dock (s); also the truth's unless {@link #truthPullS} is set. */
        public double pullS = 2.5;
        /** NaN: the same as the planner's. */
        public double truthHit = Double.NaN;
        /** NaN: the same as the planner's. */
        public double truthPullS = Double.NaN;
        /** The truth's drive legs and sweeps over the planner's times (1: the planner's model). */
        public double legScale = 1.0;
        /** The HIVE mid-tip window (s). NaN: the same as the planner's. */
        public double truthTipWindowS = Double.NaN;
        public boolean timeline;
        /** Moves into a tipping CELL's G409 keep-out wait out the fall window (off: drive through). */
        public boolean spillKeepOut;
    }

    public static final class Result {
        public int alliancePts;
        public int autoTips;
        public int lateTips;
        public boolean left;
        public boolean parked;
        /** When the robot came to rest on its park spot (s; NaN: never). */
        public double parkS = Double.NaN;
        public int g402;
        public int g407;
        public int g417;
        public int g409;
        /** Moves held for a fall window, and the time they waited (s). */
        public int fallHolds;
        public double fallWaitS;
        public int fallbacksUsed;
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

    // The truth.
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
    // What the robot believes.
    private final double[] belief = new double[VolleyModel.BINS];
    private boolean beliefUpAud = true;
    private final Run run = new Run();
    private boolean running;

    public AutoMatchSim(Options opts) {
        this.o = opts;
        this.cfg = PlannerConfig.withRates(opts.oracle ? 1.0 : opts.hit, opts.pullS);
        this.rng = new Random(opts.seed * 7919L + 17L);
        NanoSource fixed = () -> 0L;
        this.worker = ComputeWorker.inline(fixed);
        PlannerService planner = new PlannerService(worker, fixed, cfg, legs);
        this.director = new AutoDirector(planner, legs, cfg);
        this.ref = new AutoReferee(cfg.lateTipReleaseS);
    }

    /** The truth's post-TIP dead time: from the tipping ball's landing until the robot's fire gate opens (s). */
    private double tipDeadS() {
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
        thr[0] = tipThreshold();
        thr[1] = tipThreshold();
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
        // A TIP in its swing completes in the transition.
        truthTo(AutoReferee.TRANSITION_END_S);
        res.autoTips = ref.autoTips();
        res.lateTips = ref.lateTips();
        res.left = ref.left();
        res.parked = ref.parked();
        res.alliancePts = ref.alliancePoints();
        res.g402 = ref.g402();
        res.g407 = ref.g407();
        res.g417 = ref.g417();
        res.g409 = ref.g409();
        res.fallbacksUsed = director.fallbacksUsed;
        return res;
    }

    /** The fill (thirds of a ball) that tips a CELL, drawn from the ramp. */
    private int tipThreshold() {
        int low = (int) StrictMath.round(cfg.rampLowThirds());
        int top = (int) StrictMath.round(cfg.thresholdThirds());
        return low + 1 + rng.nextInt(Math.max(1, top - low));
    }

    private void decide() {
        for (int k = 0; k < 3; k++) {
            buildSnap();
            int d = director.update(snap, t, running, run.task, running ? run.distToGoal(t) : Double.NaN, next);
            if (d == AutoDirector.START) {
                if (running) {
                    log(String.format("%5.1f-%5.1f %-22s replaced (%s)", run.t0, t, label(run.task), run.note));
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
        snap.spun = spun;
        snap.ourUpIsAudience = beliefUpAud;
        // The robot's view: the mid-tip window opens a tag latency after the tipping ball lands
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
                for (int i = 0; i < cellPollen[0]; i++) {
                    if (rng.nextDouble() < TaskScorer.SPILL_SHARE) {
                        wallRow++;
                    }
                }
                wallRowReadyS = tipCompleteS + TaskScorer.SPILL_READY_S;
            }
            cellFill[old] = 0;
            cellPollen[old] = 0;
            upAud = !upAud;
            int nu = upAud ? 0 : 1;
            cellFill[nu] = 0;
            cellPollen[nu] = 0;
            thr[nu] = tipThreshold();
            beliefUpAud = upAud;
            VolleyModel.delta(belief, 0);
            log(String.format("%5.1f       TIP %d complete (%s CELL now up)", tipCompleteS, ref.tips(),
                    upAud ? "audience" : "rear"));
            tipLandS = Double.NaN;
            tipCompleteS = Double.NaN;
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
        // The believed fill: one ball at the planner's rate, no TIP seen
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

    private void startRun(Task task) {
        Run r = run;
        r.reset(task, t, x, y, h);
        running = true;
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
                    r.endT = Double.POSITIVE_INFINITY; // until the last ball
                }
                r.nextRelease = Math.min(r.fireFrom, cfg.lateTipReleaseS + 1.0);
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
    }

    /** {@link #fallHoldPath} on a straight move. */
    private double fallHold(Run r, double tStart, double durS, double ex, double ey, double eh) {
        return fallHoldPath(r, tStart, durS, 0, null, ex, ey, eh);
    }

    /**
     * The start time of a move from the run's last point through {@code nCorners} corners ({@code cs}: x, y pairs) to
     * (ex, ey, eh): with {@link Options#spillKeepOut} on, a move that enters the tipping CELL's keep-out during its
     * fall window waits in place until the window ends.
     */
    private double fallHoldPath(Run r, double tStart, double durS, int nCorners, double[] cs, double ex, double ey,
                                double eh) {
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
        while (!r.done) {
            double te = r.nextEvent();
            if (te > tn + 1e-9) {
                break;
            }
            truthTo(te);
            r.pose(te);
            r.handle(te);
        }
        truthTo(tn);
        if (!r.done && r.waitTip && beliefUpAud != r.upAtStart) {
            r.finishAt(tn, true, "TIP seen");
        }
        r.pose(Math.min(tn, r.lastPointT()));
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

    /** The running task's truth timeline, reset per task. */
    private final class Run {
        static final int MAX_PTS = 10;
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
            double total = legs.legTimeS(fx, fy, fh, x, y, hh, false) * factor;
            int c = DetourLegTimes.route(fx, fy, x, y, corners);
            tStart = fallHoldPath(this, tStart, total, c, corners, x, y, hh);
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

        void pose(double t) {
            if (t <= pt[0]) {
                x = px[0];
                y = py[0];
                h = ph[0];
                return;
            }
            for (int i = 1; i < n; i++) {
                if (t <= pt[i]) {
                    double u = pt[i] > pt[i - 1] ? (t - pt[i - 1]) / (pt[i] - pt[i - 1]) : 1.0;
                    x = px[i - 1] + u * (px[i] - px[i - 1]);
                    y = py[i - 1] + u * (py[i] - py[i - 1]);
                    h = u < 1.0 ? (onMove ? StrictMath.atan2(py[i] - py[i - 1], px[i] - px[i - 1]) : ph[i]) : ph[i];
                    return;
                }
            }
            x = px[n - 1];
            y = py[n - 1];
            h = ph[n - 1];
        }

        void handle(double te) {
            if (task.kind == TaskKind.SHOOT && fired < want && te >= nextRelease - 1e-9 && te < endT + 1e-9) {
                // the fire gate: never past the late-release time, never while the CELL swings
                if (te > cfg.lateTipReleaseS + 1e-9 || te > fireUntil + 1e-9) {
                    want = fired;
                    if (Double.isInfinite(endT)) {
                        endT = te;
                    }
                    return;
                }
                if (!Double.isNaN(tipLandS) && te >= tipLandS && te < tipCompleteS) {
                    nextRelease = tipCompleteS;
                    return;
                }
                if (PlanField.shotQuality(x, y, h, beliefUpAud) < TaskScorer.MIN_QUALITY) {
                    // No shot from here: the CELL flipped, or the lane left the cone.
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
                release(te, x, y, h, onMove);
                fired++;
                if (held <= 0) {
                    want = fired;
                }
                if (fired >= want) {
                    note = "fired " + fired + " hit " + hits + (lost > 0 ? " lost " + lost : "");
                    if (Double.isInfinite(endT)) {
                        endT = te + 0.05;
                    }
                } else {
                    nextRelease = te + cfg.cadencePollenS;
                }
                return;
            }
            if (source >= 0 && pickIdx < pickN && te >= sweepFrom + sweepS * (pickIdx + 0.5) / pickN - 1e-9
                    && te < endT + 1e-9) {
                pickIdx++;
                if (held < 4 && (o.oracle || rng.nextDouble() < pickRate)) {
                    held++;
                    picked++;
                    if (source == Lanes.GARDEN) {
                        gardenLeft--;
                    } else if (source == Lanes.PARTNER_DROP) {
                        dropLeft--;
                    } else {
                        wallRow--;
                    }
                    ref.held(held);
                }
                return;
            }
            if (!Double.isNaN(parkAt) && te >= parkAt - 1e-9) {
                parkAt = Double.NaN;
                if (parkSpot && Double.isNaN(res.parkS)) {
                    res.parkS = te;
                }
                return;
            }
            if (te >= endT - 1e-9) {
                if (flower >= 0) {
                    int f = flower;
                    int gain = Math.min(flowerLeft[f], 4 - held);
                    if (gain > 0 && !o.oracle && rng.nextDouble() > cfg.flowerDrainAll) {
                        gain--;
                    }
                    flowerLeft[f] -= gain;
                    held += gain;
                    finishAt(te, gain > 0, "pulled " + gain);
                    return;
                }
                if (task.kind == TaskKind.SHOOT) {
                    if (parkSpot && Double.isNaN(res.parkS)) {
                        res.parkS = te;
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
