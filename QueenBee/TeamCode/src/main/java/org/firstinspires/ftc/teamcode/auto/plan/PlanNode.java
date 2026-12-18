package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * One state of the search (AUTO-PLANNER.md 8.2): time, pose, what is held, the up CELL's side and fill belief, what
 * the sources still hold, and the points earned so far on this branch. Preallocated in the {@link HorizonSearch}
 * pool; {@link #copyFrom} and {@link #fromSnapshot} never allocate. RED frame, meters, seconds.
 */
public final class PlanNode {
    public double t;
    public double x;
    public double y;
    public double h;
    public int heldPollen;
    public int heldNectar;
    public boolean upAudience;
    /** The earliest time the up CELL takes a shot (a TIP in progress swings it for a while). */
    public double cellReadyS;
    public final double[] pmf = new double[VolleyModel.BINS];
    /** Expected balls still in the GARDEN, the partner row, and the wall row (own NECTAR of it apart). */
    public double garden;
    public double drop;
    public double wallRow;
    public double wallRowNectar;
    /** When the wall row is ready (s; a spill rolls for a while). */
    public double wallRowReadyS;
    public double wallRowXMin;
    public double wallRowXMax;
    /** Expected POLLEN in our two FLOWERs (0 alliance wall, 1 rear). */
    public final double[] flower = new double[PlanField.OUR_FLOWERS];
    /** Seen singles already taken on this branch (bit i = seen ball i). */
    public int seenTaken;
    public int pullsDone;
    public boolean parked;
    public boolean leftStart;
    public boolean spun;
    public boolean poseTrusted;
    /** TeleOp: the wall row has been scanned on this branch (AUTONOMY.md 6.3). */
    public boolean scanned;
    /** The partner's volley into our CELL has been applied on this branch. */
    public boolean partnerVolleyDone;
    /** Expected points on this branch (AUTO: TIPs, LEAVE, PARK; TeleOp: TIPs, elements). */
    public double pts;
    /** Expected TIPs on this branch. */
    public double tips;
    /** The probability of this branch from its chance split (1 without a split). */
    public double prob;
    /** Chance splits used on the path to this node. */
    public int splits;
    /** Commitment: the running task's kind ordinal and target (-1: none). */
    public int commitKind;
    public int commitTarget;

    /** The root from a snapshot (the planner's own copy). */
    public void fromSnapshot(WorldSnapshot s, PlannerConfig c) {
        t = s.tS;
        x = s.xM;
        y = s.yM;
        h = s.headingRad;
        heldPollen = s.heldPollenEq();
        heldNectar = s.heldNectar;
        int extra = s.heldCount - heldPollen - heldNectar;
        if (extra > 0) {
            heldPollen += extra;
        }
        upAudience = s.ourUpIsAudience;
        // mid-tip now: the window may have just opened, so the rest of it is at most the whole window
        cellReadyS = s.midTip ? s.tS + c.hiveTipWindowS : s.tS;
        double sum = 0.0;
        for (int i = 0; i < VolleyModel.BINS; i++) {
            pmf[i] = s.fillPmf[i];
            sum += pmf[i];
        }
        if (sum <= 0.0) {
            VolleyModel.delta(pmf, 0);
        }
        if (s.midTip) {
            // a TIP is in progress: once it settles the other CELL is up, and empty
            upAudience = !s.ourUpIsAudience;
            VolleyModel.delta(pmf, 0);
        }
        int preset = s.partnerPreset;
        garden = s.gardenExp * PartnerModel.gardenAvail(preset, c);
        if (garden < 0.5 && !s.gardenTaken && s.ballCount == 0 && s.horizon == Horizon.AUTO) {
            garden = Lanes.ROW_BALLS * PartnerModel.gardenAvail(preset, c); // no priors yet: the GARDEN's start count
        }
        drop = s.partnerDropExp;
        if (drop < 0.5 && PartnerModel.hasDropRow(preset) && !s.dropRowTaken && s.ballCount == 0) {
            drop = Lanes.ROW_BALLS; // the world gave no priors (nothing seen yet): the INIT declaration stands
        }
        wallRow = s.wallRowExp;
        wallRowNectar = s.wallRowNectar;
        wallRowReadyS = s.tS;
        wallRowXMin = s.wallRowXMin;
        wallRowXMax = s.wallRowXMax;
        flower[0] = flowerBelief(s, WorldView.FLOWER_OUR_WALL);
        flower[1] = flowerBelief(s, WorldView.FLOWER_OUR_REAR);
        seenTaken = 0;
        pullsDone = s.pullsDone;
        parked = s.parked;
        leftStart = s.leftStart;
        spun = s.spun;
        poseTrusted = s.poseTrusted;
        scanned = false;
        partnerVolleyDone = Double.isNaN(PartnerModel.volleyTimeS(preset)) || s.tS >= PartnerModel.volleyTimeS(preset);
        pts = 0.0;
        tips = 0.0;
        prob = 1.0;
        splits = 0;
        commitKind = s.commitKind;
        commitTarget = s.commitTarget;
    }

    private static double flowerBelief(WorldSnapshot s, int f) {
        // FlowerState order: FULL, PARTIAL, RELEASED, UNKNOWN
        int st = s.flowerState[f];
        if (st == 2) {
            return 0.0;
        }
        double p = s.flowerPollen[f];
        return Double.isNaN(p) ? (st == 3 ? 2.0 : 4.0) : Math.max(0.0, p);
    }

    public int held() {
        return heldPollen + heldNectar;
    }

    public void copyFrom(PlanNode o) {
        t = o.t;
        x = o.x;
        y = o.y;
        h = o.h;
        heldPollen = o.heldPollen;
        heldNectar = o.heldNectar;
        upAudience = o.upAudience;
        cellReadyS = o.cellReadyS;
        System.arraycopy(o.pmf, 0, pmf, 0, VolleyModel.BINS);
        garden = o.garden;
        drop = o.drop;
        wallRow = o.wallRow;
        wallRowNectar = o.wallRowNectar;
        wallRowReadyS = o.wallRowReadyS;
        wallRowXMin = o.wallRowXMin;
        wallRowXMax = o.wallRowXMax;
        flower[0] = o.flower[0];
        flower[1] = o.flower[1];
        seenTaken = o.seenTaken;
        pullsDone = o.pullsDone;
        parked = o.parked;
        leftStart = o.leftStart;
        spun = o.spun;
        poseTrusted = o.poseTrusted;
        scanned = o.scanned;
        partnerVolleyDone = o.partnerVolleyDone;
        pts = o.pts;
        tips = o.tips;
        prob = o.prob;
        splits = o.splits;
        commitKind = o.commitKind;
        commitTarget = o.commitTarget;
    }
}
