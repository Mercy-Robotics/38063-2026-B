package org.firstinspires.ftc.teamcode.shot;

/**
 * One surface read: the values at a point, and the R and dz weights {@link ShotSurface#prepare} set once per solve
 * pass.
 */
public final class SurfaceSample {
    public double vgMps;
    public double tofS;
    public double descentRad;
    public double arriveMps;
    public double dzdvS;
    public double dzdthM;
    public boolean feasible;
    /** The {@link NoShotReason} bit; 0 when feasible. */
    public int reason;

    // cursor, set by prepare
    boolean prepared;
    int prepReason;
    int ir;
    double fr;
    int idz;
    double fdz;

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

    /** The prepared range and height are on the grid. */
    public boolean preparedOk() {
        return prepared && prepReason == 0;
    }
}
