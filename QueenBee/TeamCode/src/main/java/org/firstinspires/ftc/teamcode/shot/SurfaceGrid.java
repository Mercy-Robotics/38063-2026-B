package org.firstinspires.ftc.teamcode.shot;

/**
 * A shot surface's grid: range R, height gain dz (aim minus release), and ground elevation theta, plus the builder's
 * launch-speed sweep. Immutable; part of the surface's input block.
 */
public final class SurfaceGrid {
    private static final double DEG = Math.PI / 180.0;

    public final double rStartM;
    public final double rStepM;
    public final int rCount;
    public final double dzStartM;
    public final double dzStepM;
    public final int dzCount;
    public final double thetaStartRad;
    public final double thetaStepRad;
    public final int thetaCount;
    public final double vStartMps;
    public final double vStepMps;
    public final int vCount;

    public SurfaceGrid(double rStartM, double rStepM, int rCount, double dzStartM, double dzStepM, int dzCount,
                       double thetaStartRad, double thetaStepRad, int thetaCount, double vStartMps, double vStepMps,
                       int vCount) {
        if (rCount < 2 || dzCount < 2 || thetaCount < 2 || vCount < 2 || !(rStepM > 0) || !(dzStepM > 0)
                || !(thetaStepRad > 0) || !(vStepMps > 0)) {
            throw new IllegalArgumentException("SurfaceGrid: every axis needs 2 or more points and a positive step");
        }
        this.rStartM = rStartM;
        this.rStepM = rStepM;
        this.rCount = rCount;
        this.dzStartM = dzStartM;
        this.dzStepM = dzStepM;
        this.dzCount = dzCount;
        this.thetaStartRad = thetaStartRad;
        this.thetaStepRad = thetaStepRad;
        this.thetaCount = thetaCount;
        this.vStartMps = vStartMps;
        this.vStepMps = vStepMps;
        this.vCount = vCount;
    }

    /** 0.60 to 4.40 m, 0.70 to 1.20 m, and 15 to 85 deg. */
    public static SurfaceGrid hive() {
        return new SurfaceGrid(0.60, 0.05, 77, 0.70, 0.05, 11, 15 * DEG, DEG, 71, 2.0, 0.02, 451);
    }

    /** The FLOWER lob: 0.25 to 0.60 m, -0.10 to 0.20 m, and 73 to 82 deg. */
    public static SurfaceGrid lob() {
        return new SurfaceGrid(0.25, 0.025, 15, -0.10, 0.10, 4, 73 * DEG, DEG, 10, 2.0, 0.02, 451);
    }

    public double r(int i) {
        return rStartM + i * rStepM;
    }

    public double dz(int i) {
        return dzStartM + i * dzStepM;
    }

    public double theta(int i) {
        return thetaStartRad + i * thetaStepRad;
    }

    public double v(int i) {
        return vStartMps + i * vStepMps;
    }

    public double rEndM() {
        return r(rCount - 1);
    }

    public double dzEndM() {
        return dz(dzCount - 1);
    }

    public double thetaEndRad() {
        return theta(thetaCount - 1);
    }

    public int cells() {
        return rCount * dzCount * thetaCount;
    }

    /** The 12 numbers in input-block order. */
    public void toBlock(double[] out, int offset) {
        out[offset] = rStartM;
        out[offset + 1] = rStepM;
        out[offset + 2] = rCount;
        out[offset + 3] = dzStartM;
        out[offset + 4] = dzStepM;
        out[offset + 5] = dzCount;
        out[offset + 6] = thetaStartRad;
        out[offset + 7] = thetaStepRad;
        out[offset + 8] = thetaCount;
        out[offset + 9] = vStartMps;
        out[offset + 10] = vStepMps;
        out[offset + 11] = vCount;
    }

    public static SurfaceGrid fromBlock(double[] b, int o) {
        return new SurfaceGrid(b[o], b[o + 1], (int) b[o + 2], b[o + 3], b[o + 4], (int) b[o + 5], b[o + 6], b[o + 7],
                (int) b[o + 8], b[o + 9], b[o + 10], (int) b[o + 11]);
    }

    public boolean sameAs(SurfaceGrid o) {
        return rStartM == o.rStartM && rStepM == o.rStepM && rCount == o.rCount && dzStartM == o.dzStartM
                && dzStepM == o.dzStepM && dzCount == o.dzCount && thetaStartRad == o.thetaStartRad
                && thetaStepRad == o.thetaStepRad && thetaCount == o.thetaCount && vStartMps == o.vStartMps
                && vStepMps == o.vStepMps && vCount == o.vCount;
    }
}
