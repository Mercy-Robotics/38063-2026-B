package org.firstinspires.ftc.teamcode.shot;

/**
 * One surface read (SHOT-PHYSICS.md 8.1, 8.4) and its prepared R and dz weights. {@link ShotSurface#prepare} fills the
 * cursor part once per solve pass; {@link ShotSurface#lookup(SurfaceSample, double)} fills the values for each
 * elevation candidate. Preallocated; allocation-free.
 */
public final class SurfaceSample {
    // ---- values (the 6 fields of 8.1 at the looked-up point)
    public double vgMps;
    public double tofS;
    public double descentRad;
    public double arriveMps;
    public double dzdvS;
    public double dzdthM;
    /** The read gave a value. */
    public boolean feasible;
    /** The {@link NoShotReason} bit when not feasible (0 when feasible). */
    public int reason;

    // ---- cursor (prepare)
    boolean prepared;
    int prepReason;
    int ir;
    double fr;
    int idz;
    double fdz;
    double rangeM;
    double dzM;

    /** Clears the values and the cursor. */
    public void clear() {
        vgMps = Double.NaN;
        tofS = Double.NaN;
        descentRad = Double.NaN;
        arriveMps = Double.NaN;
        dzdvS = Double.NaN;
        dzdthM = Double.NaN;
        feasible = false;
        reason = 0;
        prepared = false;
        prepReason = 0;
        ir = 0;
        fr = 0.0;
        idz = 0;
        fdz = 0.0;
        rangeM = 0.0;
        dzM = 0.0;
    }

    void refuse(int bit) {
        vgMps = Double.NaN;
        tofS = Double.NaN;
        descentRad = Double.NaN;
        arriveMps = Double.NaN;
        dzdvS = Double.NaN;
        dzdthM = Double.NaN;
        feasible = false;
        reason = bit;
    }

    /** The prepared range and height (m). */
    public double rangeM() {
        return rangeM;
    }

    public double dzM() {
        return dzM;
    }

    /** True when {@link ShotSurface#prepare} accepted the range and height. */
    public boolean preparedOk() {
        return prepared && prepReason == 0;
    }

    public void copyFrom(SurfaceSample o) {
        vgMps = o.vgMps;
        tofS = o.tofS;
        descentRad = o.descentRad;
        arriveMps = o.arriveMps;
        dzdvS = o.dzdvS;
        dzdthM = o.dzdthM;
        feasible = o.feasible;
        reason = o.reason;
        prepared = o.prepared;
        prepReason = o.prepReason;
        ir = o.ir;
        fr = o.fr;
        idz = o.idz;
        fdz = o.fdz;
        rangeM = o.rangeM;
        dzM = o.dzM;
    }
}
