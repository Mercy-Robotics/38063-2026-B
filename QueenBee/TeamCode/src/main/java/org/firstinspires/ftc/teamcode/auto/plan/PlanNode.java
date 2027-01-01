package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.shot.CellCount;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * One state of the search: time, pose, what is held, the up CELL, what the sources still hold, and the points earned on
 * this branch. Pooled; copying never allocates. RED frame, meters, seconds.
 */
public final class PlanNode {
    public double t;
    public double x;
    public double y;
    public double h;
    public int heldPollen;
    public int heldNectar;
    public boolean upAudience;
    /** The earliest time the up CELL takes a shot (s). */
    public double cellReadyS;
    public final double[] pmf = new double[VolleyModel.BINS];
    /** Expected balls still in the GARDEN, the partner row, and the wall row, and the row's share of own NECTAR. */
    public double garden;
    public double drop;
    public double wallRow;
    public double wallRowNectar;
    /** When a spill has stopped rolling (s). */
    public double wallRowReadyS;
    public double wallRowXMin;
    public double wallRowXMax;
    /** Expected POLLEN in our two FLOWERs (0 alliance wall, 1 rear). */
    public final double[] flower = new double[PlanField.OUR_FLOWERS];
    /** Bit i: seen ball i was taken on this branch. */
    public int seenTaken;
    public int pullsDone;
    public boolean parked;
    public boolean leftStart;
    public boolean spun;
    public boolean poseTrusted;
    /** TeleOp: the wall row has been scanned on this branch. */
    public boolean scanned;
    public boolean partnerVolleyDone;
    /** Expected points on this branch (AUTO: TIPs, LEAVE, PARK; TeleOp: TIPs, elements). */
    public double pts;
    /** Expected TIPs on this branch. */
    public double tips;
    /** Chance splits on the path to this node. */
    public int splits;
    /** The running task's kind ordinal and target (-1: none). */
    public int commitKind;
    public int commitTarget;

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
        // the window may have just opened, so allow all of it
        cellReadyS = s.midTip ? s.tS + c.hiveTipWindowS : s.tipDue ? s.tS + CellCount.NEXT_CELL_S : s.tS;
        double sum = 0.0;
        for (int i = 0; i < VolleyModel.BINS; i++) {
            pmf[i] = s.fillPmf[i];
            sum += pmf[i];
        }
        if (sum <= 0.0) {
            VolleyModel.delta(pmf, 0);
        }
        if (s.midTip || s.tipDue) {
            // a TIP is in progress or due: once it settles the other CELL is up, and empty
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
            drop = Lanes.ROW_BALLS; // nothing seen yet: the INIT declaration stands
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
        splits = o.splits;
        commitKind = o.commitKind;
        commitTarget = o.commitTarget;
    }
}
