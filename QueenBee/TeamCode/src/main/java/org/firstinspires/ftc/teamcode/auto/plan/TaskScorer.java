package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.world.TrackKind;

/**
 * Applies one task to a search node (AUTO-PLANNER.md 7 and 8.3): the leg, the action's time, its expected points, and
 * the state after it, under the horizon's rules.
 * <ul>
 *   <li><b>AUTO</b> (6.1): TIPs are worth 20 when the tipping ball leaves by {@code lateTipReleaseS} (29.4 s; the TIP may
 *   complete in the transition, manual 10.5.B); every plan keeps the park reachable (arrival p90 plus settle by
 *   30 s less the end-stop and park margins); a SHOOT may be fired on the move on the leg into PARK (the task ends
 *   parked); two FLOWER pulls are allowed when the pull time fits; LEAVE (3) needs the robot off every wall at
 *   30 s; AUTO PARK 5, plus the SWARM insurance when the partner may not park.</li>
 *   <li><b>TELEOP</b> (6.2): points per second over the rolling window (free time valued at {@code rhoPtsPerS}),
 *   SCAN and YIELD, the LOADING ZONE NECTAR, seen balls over the whole field.</li>
 *   <li><b>ENDGAME</b> (6.4, DEC-12): p90 times, every task done before the forced park's start, the elements left in
 *   the up CELL worth 2 each at the end, the FLOWER NECTAR only through its gate.</li>
 * </ul>
 * Robot tracks near a leg cost time and a risk penalty (AUTO-PLANNER.md 7.5). A SHOOT whose TIP chance is uncertain may
 * split into a tipped and an untipped child (one chance split per path); otherwise the child follows the likelier
 * outcome and the points are the expectation. Main thread or worker; one instance per thread; zero allocation.
 */
public final class TaskScorer {
    public static final double AUTO_END_S = 30.0;
    public static final double TELEOP_END_S = 120.0;
    public static final double TIP_PTS = 20.0;
    public static final double LEAVE_PTS = 3.0;
    public static final double PARK_PTS = 5.0;
    public static final double ELEMENT_PTS = 2.0;
    /** A POLLEN-equivalent's share of a TIP (20 / 8). */
    public static final double PTS_PER_EQ = 2.5;
    /** The bottom NECTAR bonus (manual Table 10-2): the FLOWER NECTAR's public value. */
    public static final double FLOWER_NECTAR_PTS = 5.0;
    /** Share of a tipped audience CELL's POLLEN that rolls to the audience wall on our half, and its roll time [est]. */
    public static final double SPILL_SHARE = 0.3;
    public static final double SPILL_READY_S = 2.5;
    /** POLLEN-equivalents of the starting CELL's staged NECTAR (never spill pickups of ours in AUTO). */
    public static final double START_NECTAR_EQ = 5.0;
    public static final double SEEN_PICKUP_S = 0.3;
    public static final double RELOCALIZE_S = 0.5;
    public static final double LOADING_PICKUP_S = 0.8;
    public static final double FLOWER_NECTAR_S = 3.0;
    /** Risk near a robot track: points and time (AUTO-PLANNER.md 7.5) [est], and the clearance kept (m). */
    public static final double RISK_PTS = 2.0;
    public static final double RISK_TIME_S = 0.5;
    public static final double TRACK_CLEAR_M = 0.15;
    /** The TeleOp forced park's start when the snapshot has none (s TeleOp elapsed) [est]. */
    public static final double DEFAULT_FORCED_PARK_S = 112.0;
    /** SHOOT targets: a spot id, {@link PlanField#SPOT_HERE}, or this plus a park spot (on the move into PARK). */
    public static final int SHOT_INTO_PARK = 100;
    /** Below this shot quality a spot is not used. */
    public static final double MIN_QUALITY = 0.5;
    /** The share of the TeleOp carry value an AUTO leaf counts [est]. */
    public static final double AUTO_CARRY = 0.2;
    /** A chance split needs the TIP chance inside this band. */
    public static final double SPLIT_LOW = 0.2;
    public static final double SPLIT_HIGH = 0.8;
    /** Samples along the leg into PARK for the on-the-move volley. */
    public static final int MOVE_SAMPLES = 9;
    /** TeleOp: a wall row not yet scanned is swept with this share of the spill pick rate (unsure positions) [est]. */
    public static final double UNSCANNED_FACTOR = 0.6;

    public static final int INFEASIBLE = 0;
    public static final int ONE = 1;
    public static final int SPLIT = 2;

    private PlannerConfig cfg;
    private TimingModel timing;
    private WorldSnapshot root;
    private final VolleyModel volley = new VolleyModel();
    private final double[] lane = new double[Lanes.OUT_LEN];
    private final double[] pmfA = new double[VolleyModel.BINS];
    /** The tipped branch's probability after a {@link #SPLIT} (child = tipped, childB = untipped). */
    public double pSplit;
    /** The last apply's TIP chance (SHOOT) and balls fired. */
    public double lastPTip;
    public int lastFired;

    /** Binds the config, the timing model, and the root snapshot (its tracks, partner preset, and horizon). */
    public void bind(PlannerConfig cfg, TimingModel timing, WorldSnapshot root) {
        this.cfg = cfg;
        this.timing = timing;
        this.root = root;
    }

    public PlannerConfig cfg() {
        return cfg;
    }

    public TimingModel timing() {
        return timing;
    }

    public WorldSnapshot root() {
        return root;
    }

    public Horizon horizon() {
        return root.horizon;
    }

    public boolean auto() {
        return root.horizon == Horizon.AUTO;
    }

    // ------------------------------------------------------------------------------------------------ deadlines

    /** The last time a ball may leave the robot on this horizon. */
    public double releaseDeadline() {
        return auto() ? cfg.lateTipReleaseS : hardEnd();
    }

    /** AUTO: the park must be complete by this time. */
    public double parkDeadline() {
        return AUTO_END_S - cfg.endStopMarginS - cfg.parkMarginS;
    }

    /** TeleOp: the forced park's start (every task ends before it). */
    public double hardEnd() {
        if (auto()) {
            return AUTO_END_S;
        }
        return Double.isNaN(root.forcedParkS) ? DEFAULT_FORCED_PARK_S : root.forcedParkS;
    }

    /** TeleOp: the rolling window's end. */
    public double windowEnd() {
        return Math.min(root.tS + cfg.teleopHorizonS, hardEnd());
    }

    /** The p90 of a time on this horizon (ENDGAME is risk-aware: p90 everywhere). */
    private double dur(double meanS) {
        return root.horizon == Horizon.ENDGAME ? meanS * cfg.timeP90Factor : meanS;
    }

    /** The earliest p90 arrival time at a park spot (other than the partner's) from a pose, settle included. */
    public double parkCostP90(double x, double y, double h) {
        int partnerSpot = PartnerModel.partnerParkSpot(root.partnerPreset, cfg);
        double best = Double.MAX_VALUE;
        for (int k = 0; k < ParkSpots.COUNT; k++) {
            if (k == partnerSpot) {
                continue;
            }
            double t = timing.leg(x, y, h, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k));
            best = Math.min(best, t);
        }
        return best * cfg.timeP90Factor + cfg.parkSettleS;
    }

    /** The best park spot by arrival time (other than the partner's). */
    public int bestPark(double x, double y, double h) {
        int partnerSpot = PartnerModel.partnerParkSpot(root.partnerPreset, cfg);
        int best = -1;
        double bestT = Double.MAX_VALUE;
        for (int k = 0; k < ParkSpots.COUNT; k++) {
            if (k == partnerSpot) {
                continue;
            }
            double t = timing.leg(x, y, h, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k));
            if (t < bestT) {
                bestT = t;
                best = k;
            }
        }
        return best;
    }

    /** AUTO: after a task ending at {@code t} at a pose, the park is still reachable in time. */
    private boolean parkReachable(double t, double x, double y, double h) {
        return !auto() || t + parkCostP90(x, y, h) <= parkDeadline() + 1e-9;
    }

    // ------------------------------------------------------------------------------------------------ apply

    /**
     * Applies {@code task} to {@code parent}. Returns {@link #INFEASIBLE}, {@link #ONE} (into {@code child}), or
     * {@link #SPLIT} ({@code child} tipped with probability {@link #pSplit}, {@code childB} untipped). {@code childB}
     * may be null when {@code allowSplit} is false.
     */
    public int apply(PlanNode parent, Task task, PlanNode child, PlanNode childB, boolean allowSplit) {
        if (parent.parked) {
            return INFEASIBLE;
        }
        child.copyFrom(parent);
        lastPTip = 0.0;
        lastFired = 0;
        switch (task.kind) {
            case SHOOT:
                return shoot(parent, task, child, childB, allowSplit);
            case COLLECT_GARDEN:
            case COLLECT_LANE:
                return lanePickup(task, child) ? ONE : INFEASIBLE;
            case COLLECT_SEEN:
                return seen(task, child) ? ONE : INFEASIBLE;
            case COLLECT_LOADING_ZONE:
                return loadingZone(task, child) ? ONE : INFEASIBLE;
            case FLOWER_PULL:
                return pull(task, child) ? ONE : INFEASIBLE;
            case FLOWER_NECTAR:
                return flowerNectar(task, child) ? ONE : INFEASIBLE;
            case WAIT_FOR_TIP:
                return waitForTip(child) ? ONE : INFEASIBLE;
            case PARK:
                return park(task, child) ? ONE : INFEASIBLE;
            case RELOCALIZE:
                return relocalize(task, child) ? ONE : INFEASIBLE;
            case SCAN:
                return scan(child) ? ONE : INFEASIBLE;
            case YIELD:
                return yieldStep(child) ? ONE : INFEASIBLE;
            default:
                return INFEASIBLE;
        }
    }

    /** Moves the node along a leg (detour, risk) and returns the arrival time. */
    private double drive(PlanNode n, double tx, double ty, double th) {
        double legT = dur(timing.leg(n.x, n.y, n.h, tx, ty, th));
        double risk = trackRisk(n, tx, ty, legT);
        if (risk > 0.0) {
            legT += RISK_TIME_S;
            n.pts -= RISK_PTS * risk;
        }
        if (legT > 0.05 && !n.leftStart && (StrictMath.abs(tx - root.xM) > 0.05 || StrictMath.abs(ty - root.yM) > 0.05)) {
            n.leftStart = true;
        }
        n.t += legT;
        n.x = tx;
        n.y = ty;
        n.h = th;
        return n.t;
    }

    /** Robot tracks near a straight leg (predicted to the leg's middle time): 0 to 1 per track, summed. */
    private double trackRisk(PlanNode n, double tx, double ty, double legT) {
        double risk = 0.0;
        double tMid = n.t + legT / 2.0 - root.tS;
        for (int i = 0; i < root.robotCount; i++) {
            TrackKind k = TrackKind.of(root.robotKind[i]);
            if (auto() && k == TrackKind.PARTNER) {
                continue; // the partner follows its preset in AUTO
            }
            boolean still = root.robotStationaryS[i] > 0.5;
            double rx = root.robotX[i] + (still ? 0.0 : root.robotVx[i] * tMid);
            double ry = root.robotY[i] + (still ? 0.0 : root.robotVy[i] * tMid);
            double d = segmentDistance(n.x, n.y, tx, ty, rx, ry);
            double clear = root.robotR[i] + PlanField.HALF_DIAG_M + TRACK_CLEAR_M;
            if (d < clear) {
                risk += 1.0 - d / clear;
            }
        }
        return risk;
    }

    static double segmentDistance(double ax, double ay, double bx, double by, double px, double py) {
        double dx = bx - ax;
        double dy = by - ay;
        double l2 = dx * dx + dy * dy;
        double u = l2 > 1e-12 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0;
        u = u < 0.0 ? 0.0 : u > 1.0 ? 1.0 : u;
        double ex = ax + u * dx - px;
        double ey = ay + u * dy - py;
        return StrictMath.sqrt(ex * ex + ey * ey);
    }

    /** Applies the partner's volley into our up CELL when the node's time has passed it (P2, P3, P4). */
    private void partnerVolley(PlanNode n) {
        if (n.partnerVolleyDone) {
            return;
        }
        double tv = PartnerModel.volleyTimeS(root.partnerPreset);
        if (Double.isNaN(tv) || n.t < tv) {
            return;
        }
        n.partnerVolleyDone = true;
        volley.volley(n.pmf, PartnerModel.volleyBalls(root.partnerPreset), 0, 4, PartnerModel.PARTNER_HIT,
                PartnerModel.PARTNER_HIT, cfg, false, pmfA);
        double p = volley.pTip;
        n.pts += p * TIP_PTS;
        n.tips += p;
        if (p >= 0.5) {
            tipped(n, tv + 1.0, false);
        } else {
            System.arraycopy(pmfA, 0, n.pmf, 0, VolleyModel.BINS);
        }
    }

    /** The CELL tipped (on this branch): the up side flips, the new CELL is empty, a spill may roll to the wall. */
    private void tipped(PlanNode n, double releaseS, boolean ours) {
        boolean wasAudience = n.upAudience;
        double eq = VolleyModel.meanEq(n.pmf) + 1.0;
        n.upAudience = !n.upAudience;
        VolleyModel.delta(n.pmf, 0);
        // the robot's fire gate holds for its mid-tip window after the tipping ball lands (one source with the sim)
        n.cellReadyS = Math.max(n.cellReadyS, releaseS + cfg.cellReadyAfterReleaseS());
        if (wasAudience) {
            double pollen = Math.max(0.0, eq - (n.tips < 1.0 ? START_NECTAR_EQ : 0.0));
            double spill = SPILL_SHARE * pollen;
            if (spill > 0.25) {
                n.wallRow += spill;
                n.wallRowReadyS = Math.max(n.wallRowReadyS, releaseS + SPILL_READY_S);
                if (Double.isNaN(n.wallRowXMin)) {
                    n.wallRowXMin = PlanField.GARDEN_START_X + 0.1;
                    n.wallRowXMax = PlanField.AIM_X_M;
                }
            }
        }
    }

    private int shoot(PlanNode parent, Task task, PlanNode child, PlanNode childB, boolean allowSplit) {
        int held = child.held();
        if (held <= 0 || !root.shooterOk) {
            return INFEASIBLE;
        }
        int spot = task.targetId;
        boolean intoPark = spot >= SHOT_INTO_PARK;
        double quality;
        boolean onMove;
        double arrive;
        double moveWindowS = 0.0;
        double legStart = child.t;
        double parkLegT = 0.0;
        if (intoPark) {
            if (!auto()) {
                return INFEASIBLE;
            }
            int k = spot - SHOT_INTO_PARK;
            if (k == PartnerModel.partnerParkSpot(root.partnerPreset, cfg)) {
                return INFEASIBLE;
            }
            double px = PlanField.parkX(k);
            double py = PlanField.parkY(k);
            double ph = PlanField.parkH(k);
            // the volley runs over the part of the straight leg that sees the up CELL
            double legT = timing.leg(child.x, child.y, child.h, px, py, ph);
            parkLegT = legT;
            double qSum = 0.0;
            int valid = 0;
            int firstValid = -1;
            for (int i = 1; i <= MOVE_SAMPLES; i++) {
                double u = i / (MOVE_SAMPLES + 1.0);
                double sx = child.x + u * (px - child.x);
                double sy = child.y + u * (py - child.y);
                double q = PlanField.shotQuality(sx, sy, StrictMath.atan2(py - child.y, px - child.x), child.upAudience);
                if (q >= MIN_QUALITY) {
                    qSum += q;
                    valid++;
                    if (firstValid < 0) {
                        firstValid = i;
                    }
                }
            }
            if (valid == 0 || PlanField.segmentHitsKeepOut(child.x, child.y, px, py)) {
                return INFEASIBLE;
            }
            quality = qSum / valid;
            moveWindowS = legT * valid / (MOVE_SAMPLES + 1.0);
            onMove = true;
            arrive = child.t + legT * firstValid / (MOVE_SAMPLES + 1.0);
        } else if (spot == PlanField.SPOT_HERE) {
            quality = PlanField.shotQuality(child.x, child.y, child.h, child.upAudience);
            onMove = false;
            arrive = child.t;
        } else {
            if (PlanField.spotAudience(spot) != child.upAudience) {
                return INFEASIBLE;
            }
            onMove = PlanField.spotOnTheMove(spot);
            if (onMove) {
                drive(child, PlanField.LA0_X, PlanField.LA0_Y, PlanField.spotH(spot));
                double laneLen = PlanField.spotX(spot) - PlanField.LA0_X;
                moveWindowS = laneLen / cfg.laneSweepMps;
                quality = PlanField.shotQuality(0.5 * (PlanField.LA0_X + PlanField.spotX(spot)), PlanField.spotY(spot),
                        PlanField.spotH(spot), child.upAudience);
            } else {
                drive(child, PlanField.spotX(spot), PlanField.spotY(spot), PlanField.spotH(spot));
                quality = PlanField.shotQuality(child.x, child.y, child.h, child.upAudience);
            }
            arrive = child.t;
        }
        if (quality < MIN_QUALITY) {
            return INFEASIBLE;
        }
        arrive = Math.max(arrive, child.cellReadyS);
        child.t = Math.max(child.t, arrive);
        partnerVolley(child);
        if (!intoPark && spot != PlanField.SPOT_HERE && PlanField.spotAudience(spot) != child.upAudience) {
            return INFEASIBLE; // the partner tipped it on this branch: this spot is now wrong
        }
        // how many balls fit before the release deadline (and inside the on-the-move window)
        int pollen = child.heldPollen;
        int maxBalls = 0;
        double deadline = releaseDeadline();
        for (int i = 0; i < held; i++) {
            double rel = arrive + dur(TimingModel.releaseOffsetS(cfg, i, pollen, onMove, child.spun));
            if (rel > deadline + 1e-9) {
                break;
            }
            if (onMove && rel - arrive > moveWindowS + 1e-9) {
                break;
            }
            maxBalls = i + 1;
        }
        if (task.count > 0) {
            maxBalls = Math.min(maxBalls, task.count);
        }
        if (maxBalls <= 0) {
            return INFEASIBLE;
        }
        double trust = child.poseTrusted ? 1.0 : 0.5;
        double move = onMove ? cfg.onMoveHitFactor : 1.0;
        double hp = cfg.pollenHit * quality * move * trust;
        double hn = cfg.nectarHit * quality * move * trust;
        volley.volley(child.pmf, pollen, child.heldNectar, maxBalls, hp, hn, cfg, true, pmfA);
        int fired = volley.fired;
        double p = volley.pTip;
        lastPTip = p;
        lastFired = fired;
        double lastRelease = arrive + dur(TimingModel.releaseOffsetS(cfg, fired - 1, pollen, onMove, child.spun));
        child.heldPollen -= volley.firedPollen;
        child.heldNectar -= volley.firedNectar;
        child.spun = true;
        child.t = intoPark ? child.t : lastRelease;
        if (intoPark) {
            int k = task.targetId - SHOT_INTO_PARK;
            if (legStart + parkLegT * cfg.timeP90Factor + cfg.parkSettleS > parkDeadline() + 1e-9) {
                return INFEASIBLE;
            }
            child.t = legStart;
            drive(child, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k));
            child.t = Math.max(child.t, lastRelease) + cfg.parkSettleS;
            parkedAt(child);
        } else if (!parkReachable(child.t, child.x, child.y, child.h)) {
            return INFEASIBLE;
        }
        boolean split = allowSplit && childB != null && child.splits < cfg.maxChanceSplits && p > SPLIT_LOW
                && p < SPLIT_HIGH && !intoPark;
        if (split) {
            childB.copyFrom(child);
            System.arraycopy(pmfA, 0, childB.pmf, 0, VolleyModel.BINS);
            childB.splits++;
            child.splits++;
            child.pts += TIP_PTS;
            child.tips += 1.0;
            tipped(child, lastRelease, true);
            pSplit = p;
            return SPLIT;
        }
        child.pts += p * TIP_PTS;
        child.tips += p;
        if (p >= 0.5) {
            tipped(child, lastRelease, true);
        } else {
            System.arraycopy(pmfA, 0, child.pmf, 0, VolleyModel.BINS);
        }
        return ONE;
    }

    private void parkedAt(PlanNode n) {
        n.parked = true;
        if (auto()) {
            n.pts += PARK_PTS + LEAVE_PTS;
            if (!PartnerModel.partnerParks(root.partnerPreset)) {
                n.pts += cfg.swarmInsurancePts;
            }
        }
    }

    private int capacity(PlanNode n) {
        return Math.max(0, VolleyModel.MAX_BALLS - n.held());
    }

    private boolean lanePickup(Task task, PlanNode n) {
        int id = task.kind == TaskKind.COLLECT_GARDEN ? Lanes.GARDEN : task.targetId;
        int cap = capacity(n);
        if (cap <= 0 || !root.intakeOk) {
            return false;
        }
        double exp;
        double pick;
        switch (id) {
            case Lanes.GARDEN:
                exp = n.garden;
                pick = cfg.gardenPick;
                break;
            case Lanes.PARTNER_DROP:
                exp = n.drop;
                pick = cfg.lanePick;
                break;
            case Lanes.WALL_ROW:
                exp = n.wallRow;
                pick = auto() || n.scanned ? (n.scanned ? cfg.seenPick : cfg.spillPick) : cfg.spillPick * UNSCANNED_FACTOR;
                break;
            default:
                return false;
        }
        int gain = Math.min(cap, (int) StrictMath.floor(exp * pick + 0.5));
        if (gain <= 0) {
            return false;
        }
        if (id == Lanes.WALL_ROW) {
            if (!laneFromNode(n)) {
                return false;
            }
            if (auto() && lane[Lanes.SX] > cfg.autoSpillXMaxM) {
                lane[Lanes.SX] = cfg.autoSpillXMaxM;
            }
        } else if (!Lanes.lane(id, root, cfg, lane)) {
            return false;
        }
        drive(n, lane[Lanes.SX], lane[Lanes.SY], lane[Lanes.H]);
        if (id == Lanes.WALL_ROW && n.t < n.wallRowReadyS) {
            n.t = n.wallRowReadyS;
        }
        double sweep = id == Lanes.GARDEN ? cfg.gardenSweepS : TimingModel.sweepS(cfg, lane[Lanes.LEN]);
        n.t += dur(sweep);
        n.x = lane[Lanes.EX];
        n.y = lane[Lanes.EY];
        n.h = lane[Lanes.H];
        int nectar = 0;
        if (id == Lanes.WALL_ROW && n.wallRow > 1e-9) {
            nectar = Math.min(gain, (int) StrictMath.floor(gain * n.wallRowNectar / n.wallRow + 0.5));
            n.wallRowNectar = Math.max(0.0, n.wallRowNectar - nectar);
        }
        n.heldPollen += gain - nectar;
        n.heldNectar += nectar;
        double left = Math.max(0.0, exp - gain / Math.max(pick, 1e-3));
        switch (id) {
            case Lanes.GARDEN:
                n.garden = left;
                break;
            case Lanes.PARTNER_DROP:
                n.drop = left;
                break;
            default:
                n.wallRow = left;
                break;
        }
        return parkReachable(n.t, n.x, n.y, n.h) && n.t <= horizonTaskEnd();
    }

    /** The wall row lane from the node (a spill on this branch may have made it). */
    private boolean laneFromNode(PlanNode n) {
        if (n.wallRow < 0.5 || Double.isNaN(n.wallRowXMin)) {
            return false;
        }
        double y = PlanField.GARDEN_START_Y;
        double ex = n.wallRowXMin + QbConfig.Size.EXTENT_FRONT_M;
        double sx = Math.min(PlanField.CENTER_X_LIMIT_M, n.wallRowXMax + QbConfig.Size.EXTENT_FRONT_M + Lanes.APPROACH_M);
        if (sx < ex + Lanes.APPROACH_M) {
            sx = ex + Lanes.APPROACH_M;
        }
        lane[Lanes.SX] = sx;
        lane[Lanes.SY] = y;
        lane[Lanes.EX] = ex;
        lane[Lanes.EY] = y;
        lane[Lanes.H] = StrictMath.PI;
        lane[Lanes.LEN] = sx - ex;
        return true;
    }

    /** The latest time a non-terminal task may end on this horizon. */
    private double horizonTaskEnd() {
        return auto() ? AUTO_END_S : hardEnd();
    }

    private boolean seen(Task task, PlanNode n) {
        int i = task.targetId;
        if (i < 0 || i >= root.seenCount || (n.seenTaken & (1 << i)) != 0 || capacity(n) <= 0 || !root.intakeOk) {
            return false;
        }
        double bx = root.seenX[i];
        double by = root.seenY[i];
        if (auto() && bx > cfg.autoSpillXMaxM) {
            return false;
        }
        int kind = root.seenKind[i];
        if (kind == WorldSnapshot.KIND_NECTAR_BLUE) {
            return false;
        }
        double hh = StrictMath.atan2(by - n.y, bx - n.x);
        double reach = QbConfig.Size.EXTENT_FRONT_M - 0.02;
        double tx = bx - reach * StrictMath.cos(hh);
        double ty = by - reach * StrictMath.sin(hh);
        if (PlanField.inKeepOut(tx, ty)) {
            return false;
        }
        drive(n, tx, ty, hh);
        n.t += dur(SEEN_PICKUP_S + (1.0 - cfg.seenPick) * 0.5);
        n.seenTaken |= 1 << i;
        if (kind == WorldSnapshot.KIND_NECTAR_RED) {
            n.heldNectar++;
        } else {
            n.heldPollen++;
        }
        return parkReachable(n.t, n.x, n.y, n.h) && n.t <= horizonTaskEnd();
    }

    private boolean loadingZone(Task task, PlanNode n) {
        if (auto() || root.loadingZoneExp < 0.5 || capacity(n) <= 0) {
            return false;
        }
        int gain = Math.min(capacity(n), (int) StrictMath.floor(root.loadingZoneExp + 0.5));
        drive(n, task.xM, task.yM, task.headingRad);
        n.t += dur(LOADING_PICKUP_S * gain);
        n.heldNectar += gain;
        return n.t <= horizonTaskEnd();
    }

    private boolean pull(Task task, PlanNode n) {
        int f = task.targetId;
        if (f < 0 || f >= PlanField.OUR_FLOWERS || !cfg.flowerPullAllowed || !root.flowerToolOk) {
            return false;
        }
        if (auto() && n.pullsDone >= cfg.pullsMaxAuto) {
            return false;
        }
        double avail = PartnerModel.flowerAvail(root.partnerPreset, f, n.t, cfg);
        double exp = n.flower[f] * avail;
        int gain = (int) StrictMath.floor(exp * (cfg.flowerDrainAll + (1.0 - cfg.flowerDrainAll) * 0.5) + 0.5);
        if (gain <= 0 || n.held() + Math.min(4, (int) StrictMath.ceil(n.flower[f] - 1e-9)) > VolleyModel.MAX_BALLS) {
            return false; // G407: the drain must fit
        }
        drive(n, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f));
        n.t += dur(TimingModel.pullS(cfg));
        n.x = PlanField.dockX(f);
        n.y = PlanField.dockY(f);
        n.h = PlanField.dockH(f);
        n.heldPollen += gain;
        n.flower[f] = 0.0;
        n.pullsDone++;
        return parkReachable(n.t, n.x, n.y, n.h) && n.t <= horizonTaskEnd();
    }

    private boolean flowerNectar(Task task, PlanNode n) {
        if (root.horizon != Horizon.ENDGAME || !cfg.flowerLobAllowed || n.heldNectar <= 0 || !root.flowerToolOk) {
            return false;
        }
        int f = task.targetId;
        if (f < 0 || f >= PlanField.OUR_FLOWERS) {
            return false;
        }
        drive(n, PlanField.preX(f), PlanField.preY(f), PlanField.dockH(f));
        n.t += dur(FLOWER_NECTAR_S);
        n.heldNectar--;
        n.pts += FLOWER_NECTAR_PTS;
        return n.t <= hardEnd();
    }

    private boolean waitForTip(PlanNode n) {
        double tv = PartnerModel.volleyTimeS(root.partnerPreset);
        if (n.partnerVolleyDone || Double.isNaN(tv)) {
            return false;
        }
        n.t = Math.max(n.t, tv + cfg.tipConfirmS);
        partnerVolley(n);
        return parkReachable(n.t, n.x, n.y, n.h);
    }

    private boolean park(Task task, PlanNode n) {
        if (!auto()) {
            return false; // TeleOp: ForcedPark owns the final drive (decision U2)
        }
        int k = task.targetId;
        if (k < 0 || k >= ParkSpots.COUNT || k == PartnerModel.partnerParkSpot(root.partnerPreset, cfg)) {
            return false;
        }
        double t0 = n.t;
        drive(n, PlanField.parkX(k), PlanField.parkY(k), PlanField.parkH(k));
        double legT = n.t - t0;
        n.t += cfg.parkSettleS;
        if (t0 + legT * cfg.timeP90Factor + cfg.parkSettleS > parkDeadline() + 1e-9 && t0 > root.tS + 1e-9) {
            return false;
        }
        parkedAt(n);
        return true;
    }

    private boolean relocalize(Task task, PlanNode n) {
        if (n.poseTrusted) {
            return false;
        }
        drive(n, task.xM, task.yM, task.headingRad);
        n.t += dur(RELOCALIZE_S);
        n.poseTrusted = true;
        return parkReachable(n.t, n.x, n.y, n.h);
    }

    private boolean scan(PlanNode n) {
        if (auto()) {
            return false;
        }
        if (n.scanned || n.wallRow < 0.5) {
            return false;
        }
        n.t += dur(cfg.scanS);
        n.scanned = true; // a scan turns the wall row's priors into sightings (AUTONOMY.md 6.3)
        return n.t <= windowEnd();
    }

    private boolean yieldStep(PlanNode n) {
        if (root.robotCount == 0) {
            return false;
        }
        n.t += dur(cfg.yieldS);
        return n.t <= horizonTaskEnd() && parkReachable(n.t, n.x, n.y, n.h);
    }

    // ------------------------------------------------------------------------------------------------ value

    /**
     * The terminal value of a node (AUTO-PLANNER.md 8.4): the resources it carries into the next phase. AUTO: the fill
     * banked in the up CELL and the held balls at their TeleOp value, LEAVE when not parked but off the walls. TELEOP: the
     * same plus the free time in the window. ENDGAME: the elements left in the up CELL at the end (2 each).
     */
    public double terminal(PlanNode n) {
        double v = 0.0;
        double eq = VolleyModel.meanEq(n.pmf);
        switch (root.horizon) {
            case AUTO:
                // AUTO counts AUTO points: the TeleOp carry of banked and held balls only breaks ties (a TIP is worth
                // 20 in either period, and the partner's TeleOp volleys share the banked fill)
                v += AUTO_CARRY * (eq * cfg.kappaBank * PTS_PER_EQ + n.held() * cfg.kappaHold * PTS_PER_EQ);
                if (!n.parked && offWalls(n.x, n.y, n.h) && n.leftStart) {
                    v += LEAVE_PTS;
                }
                break;
            case TELEOP:
                v += eq * cfg.kappaBank * PTS_PER_EQ + n.held() * cfg.kappaHold * PTS_PER_EQ;
                v += cfg.rhoPtsPerS * Math.max(0.0, windowEnd() - n.t);
                break;
            default:
                v += hitsInCellAtEnd(n) * ELEMENT_PTS;
                break;
        }
        return v;
    }

    /** Expected elements in the up CELL (POLLEN-equivalents counted as balls, NECTAR at its weight). */
    private static double hitsInCellAtEnd(PlanNode n) {
        return VolleyModel.meanEq(n.pmf);
    }

    /** The robot's footprint clears every wall by the LEAVE clearance. */
    public boolean offWalls(double x, double y, double h) {
        double e = Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_LEFT_M);
        double ext = Math.abs(StrictMath.cos(h)) * e + Math.abs(StrictMath.sin(h)) * e;
        double m = ext + cfg.leaveClearM;
        return x > m && y > m && x < PlanField.SIZE_M - m && y < PlanField.SIZE_M - m;
    }

    /** The commitment bonus for a first task equal to the running one (AUTO-PLANNER.md 8.4). */
    public double commitBonus(Task first) {
        return first.kind.ordinal() == root.commitKind && first.targetId == root.commitTarget ? cfg.commitBonusPts : 0.0;
    }
}
