package org.firstinspires.ftc.teamcode.shot;

/**
 * A shot-surface grid (SHOT-PHYSICS.md 8.1, 7.5): horizontal range R, height gain dz (aim minus release), and ground
 * elevation thetaG, each a start, a step, and a count; plus the launch-speed sweep the builder flies (8.2). Immutable;
 * part of the surface's input block. {@link #hive()} is the one HIVE grid of the design; {@link #lob()} the FLOWER lob.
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

    /**
     * The HIVE grid: R 0.60 to 4.40 m by 0.05 (77), dz 0.70 to 1.20 m by 0.05 (11), thetaG 15 to 85 deg by 1 (71);
     * launch speeds 2.00 to 11.00 m/s by 0.02 (451). 60,137 cells.
     */
    public static SurfaceGrid hive() {
        return new SurfaceGrid(0.60, 0.05, 77, 0.70, 0.05, 11, 15 * DEG, DEG, 71, 2.0, 0.02, 451);
    }

    /**
     * The FLOWER lob grid (7.5): thetaG 73 to 82 deg by 1 (10), R 0.25 to 0.60 m by 0.025 (15), height -0.10 to +0.20 m
     * by 0.10 (4); the same speed sweep. 600 cells, about 14 KB: the design's 8 KB (R by 0.05) misses the 2 mm surface
     * gate at the steep lob (p99 2.1 mm), so R is halved (docs/m4/handoffs-m4-core.md). [VERIFY SHOVEL-v2]: the range
     * span depends on where the provisional shovel's dock stop puts the robot against a FLOWER.
     */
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

    /** Cells (R x dz x thetaG). */
    public int cells() {
        return rCount * dzCount * thetaCount;
    }

    /** The grid's 12 numbers in input-block order. */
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

    /** The grid of 12 block numbers written by {@link #toBlock}. */
    public static SurfaceGrid fromBlock(double[] b, int o) {
        return new SurfaceGrid(b[o], b[o + 1], (int) b[o + 2], b[o + 3], b[o + 4], (int) b[o + 5], b[o + 6], b[o + 7],
                (int) b[o + 8], b[o + 9], b[o + 10], (int) b[o + 11]);
    }

    /** True when every number matches exactly. */
    public boolean sameAs(SurfaceGrid o) {
        return rStartM == o.rStartM && rStepM == o.rStepM && rCount == o.rCount && dzStartM == o.dzStartM
                && dzStepM == o.dzStepM && dzCount == o.dzCount && thetaStartRad == o.thetaStartRad
                && thetaStepRad == o.thetaStepRad && thetaCount == o.thetaCount && vStartMps == o.vStartMps
                && vStepMps == o.vStepMps && vCount == o.vCount;
    }
}
