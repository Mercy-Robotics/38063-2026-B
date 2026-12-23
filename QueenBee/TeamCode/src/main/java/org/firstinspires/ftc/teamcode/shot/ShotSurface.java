package org.firstinspires.ftc.teamcode.shot;

import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.zip.CRC32;

/**
 * One piece's precomputed shots: for each ground elevation, height gain, and range, six values of a ball coming down
 * through the aim point, as float32 in the order [theta][dz][R][field]. Immutable. The
 * input block (every build input as a double) and its SHA-256 identify the surface.
 */
public final class ShotSurface {
    public static final int FIELDS = 6;
    public static final int F_VG = 0;
    public static final int F_TOF = 1;
    public static final int F_DESCENT = 2;
    public static final int F_ARRIVE = 3;
    public static final int F_DZDV = 4;
    public static final int F_DZDTH = 5;

    /** Bump when the block layout or the builder's math changes. */
    public static final double BLOCK_VERSION = 1.0;
    /** Input-block layout. */
    public static final int B_VERSION = 0;
    public static final int B_PIECE = 1;
    public static final int B_DIAMETER = 2;
    public static final int B_MASS = 3;
    public static final int B_CD = 4;
    public static final int B_CL_SCALE = 5;
    public static final int B_SPIN_DECAY = 6;
    public static final int B_RHO = 7;
    public static final int B_G = 8;
    public static final int B_SPIN_RATIO = 9;
    public static final int B_STEP = 10;
    public static final int B_BUOYANCY = 11;
    public static final int B_GRID = 12;
    public static final int BLOCK_SIZE = B_GRID + 12;

    private final int piece;
    private final SurfaceGrid grid;
    private final BallSpec ball;
    private final AirSpec air;
    private final double spinRatio;
    private final double stepS;
    private final float[] data;
    private final double[] block;
    private final byte[] hash;
    private final int crc;
    private final int strideR;
    private final int strideDz;
    private final int strideTheta;

    /** Takes over {@code data}. {@code piece} is a {@link ShotParams} piece index. */
    public ShotSurface(int piece, SurfaceGrid grid, BallSpec ball, AirSpec air, double spinRatio, double stepS,
                       float[] data) {
        if (data.length != grid.cells() * FIELDS) {
            throw new IllegalArgumentException("ShotSurface: data has " + data.length + " floats, the grid needs "
                    + grid.cells() * FIELDS);
        }
        this.piece = piece;
        this.grid = grid;
        this.ball = ball;
        this.air = air;
        this.spinRatio = spinRatio;
        this.stepS = stepS;
        this.data = data;
        this.block = inputBlock(piece, ball, air, spinRatio, stepS, grid);
        this.hash = sha256(block);
        this.crc = crc32(data);
        strideR = FIELDS;
        strideDz = grid.rCount * FIELDS;
        strideTheta = grid.dzCount * strideDz;
    }

    public static double[] inputBlock(int piece, BallSpec b, AirSpec a, double spinRatio, double stepS, SurfaceGrid g) {
        double[] out = new double[BLOCK_SIZE];
        out[B_VERSION] = BLOCK_VERSION;
        out[B_PIECE] = piece;
        out[B_DIAMETER] = b.diameterM;
        out[B_MASS] = b.massKg;
        out[B_CD] = b.cd;
        out[B_CL_SCALE] = b.clScale;
        out[B_SPIN_DECAY] = b.spinDecayTauS;
        out[B_RHO] = a.rhoKgM3;
        out[B_G] = a.gMps2;
        out[B_SPIN_RATIO] = spinRatio;
        out[B_STEP] = stepS;
        out[B_BUOYANCY] = 1.0;
        g.toBlock(out, B_GRID);
        return out;
    }

    /** The doubles hash as little-endian bytes. */
    public static byte[] sha256(double[] block) {
        byte[] bytes = new byte[block.length * 8];
        for (int i = 0; i < block.length; i++) {
            long v = Double.doubleToRawLongBits(block[i]);
            for (int k = 0; k < 8; k++) {
                bytes[i * 8 + k] = (byte) (v >>> (8 * k));
            }
        }
        try {
            return MessageDigest.getInstance("SHA-256").digest(bytes);
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException("SHA-256 is missing", e);
        }
    }

    /** The floats hash as little-endian bytes. */
    public static int crc32(float[] values) {
        CRC32 c = new CRC32();
        byte[] buf = new byte[4096];
        int n = 0;
        for (float f : values) {
            int v = Float.floatToRawIntBits(f);
            buf[n] = (byte) v;
            buf[n + 1] = (byte) (v >>> 8);
            buf[n + 2] = (byte) (v >>> 16);
            buf[n + 3] = (byte) (v >>> 24);
            n += 4;
            if (n == buf.length) {
                c.update(buf, 0, n);
                n = 0;
            }
        }
        c.update(buf, 0, n);
        return (int) c.getValue();
    }

    /**
     * Sets the R and dz weights of a solve pass, or the refusal when they are off the grid. Nothing is extrapolated.
     */
    public void prepare(double rangeM, double dzM, SurfaceSample cur) {
        cur.prepared = true;
        cur.prepReason = 0;
        if (!(rangeM >= grid.rStartM)) {
            cur.prepReason = Double.isNaN(rangeM) ? NoShotReason.OUT_OF_SURFACE : NoShotReason.OUT_OF_RANGE_NEAR;
            return;
        }
        if (rangeM > grid.rEndM()) {
            cur.prepReason = NoShotReason.OUT_OF_RANGE_FAR;
            return;
        }
        if (!(dzM >= grid.dzStartM) || dzM > grid.dzEndM()) {
            cur.prepReason = NoShotReason.OUT_OF_SURFACE;
            return;
        }
        double r = (rangeM - grid.rStartM) / grid.rStepM;
        int ir = (int) r;
        if (ir > grid.rCount - 2) {
            ir = grid.rCount - 2;
        }
        cur.ir = ir;
        cur.fr = r - ir;
        double d = (dzM - grid.dzStartM) / grid.dzStepM;
        int idz = (int) d;
        if (idz > grid.dzCount - 2) {
            idz = grid.dzCount - 2;
        }
        cur.idz = idz;
        cur.fdz = d - idz;
    }

    /** {@link #prepare}, then {@link #lookup(SurfaceSample, double)}. */
    public boolean lookup(double rangeM, double dzM, double thetaGRad, SurfaceSample out) {
        prepare(rangeM, dzM, out);
        return lookup(out, thetaGRad);
    }

    /**
     * Reads the prepared cursor at an elevation: bilinear in R and dz, Catmull-Rom over 4 elevation rows. False (with
     * the reason) when an inner corner has no value.
     */
    public boolean lookup(SurfaceSample cur, double thetaGRad) {
        if (!cur.prepared) {
            cur.refuse(NoShotReason.OUT_OF_SURFACE);
            return false;
        }
        if (cur.prepReason != 0) {
            cur.refuse(cur.prepReason);
            return false;
        }
        if (!(thetaGRad >= grid.thetaStartRad) || thetaGRad > grid.thetaEndRad()) {
            cur.refuse(NoShotReason.OUT_OF_SURFACE);
            return false;
        }
        double tt = (thetaGRad - grid.thetaStartRad) / grid.thetaStepRad;
        int it = (int) tt;
        if (it > grid.thetaCount - 2) {
            it = grid.thetaCount - 2;
        }
        double t = tt - it;
        int base = cur.idz * strideDz + cur.ir * strideR;
        double w00 = (1.0 - cur.fr) * (1.0 - cur.fdz);
        double w10 = cur.fr * (1.0 - cur.fdz);
        double w01 = (1.0 - cur.fr) * cur.fdz;
        double w11 = cur.fr * cur.fdz;
        // Catmull-Rom weights
        double t2 = t * t;
        double t3 = t2 * t;
        double c0 = 0.5 * (-t + 2.0 * t2 - t3);
        double c1 = 0.5 * (2.0 - 5.0 * t2 + 3.0 * t3);
        double c2 = 0.5 * (t + 4.0 * t2 - 3.0 * t3);
        double c3 = 0.5 * (-t2 + t3);
        boolean prevOk = it - 1 >= 0;
        boolean nextOk = it + 2 <= grid.thetaCount - 1;
        for (int f = 0; f < FIELDS; f++) {
            double p1 = bilinear(it * strideTheta + base + f, w00, w10, w01, w11);
            double p2 = bilinear((it + 1) * strideTheta + base + f, w00, w10, w01, w11);
            if (p1 != p1 || p2 != p2) {
                cur.refuse(NoShotReason.OUT_OF_SURFACE);
                return false;
            }
            double p0 = prevOk ? bilinear((it - 1) * strideTheta + base + f, w00, w10, w01, w11) : Double.NaN;
            double p3 = nextOk ? bilinear((it + 2) * strideTheta + base + f, w00, w10, w01, w11) : Double.NaN;
            // a missing outer row continues the other three as a parabola, or the inner two as a line
            boolean p0Ok = p0 == p0;
            boolean p3Ok = p3 == p3;
            if (!p0Ok) {
                p0 = p3Ok ? 3.0 * p1 - 3.0 * p2 + p3 : 2.0 * p1 - p2;
            }
            if (!p3Ok) {
                p3 = p0Ok ? 3.0 * p2 - 3.0 * p1 + p0 : 2.0 * p2 - p1;
            }
            double v = c0 * p0 + c1 * p1 + c2 * p2 + c3 * p3;
            switch (f) {
                case F_VG:
                    cur.vgMps = v;
                    break;
                case F_TOF:
                    cur.tofS = v;
                    break;
                case F_DESCENT:
                    cur.descentRad = v;
                    break;
                case F_ARRIVE:
                    cur.arriveMps = v;
                    break;
                case F_DZDV:
                    cur.dzdvS = v;
                    break;
                default:
                    cur.dzdthM = v;
            }
        }
        cur.feasible = true;
        cur.reason = 0;
        return true;
    }

    private double bilinear(int i, double w00, double w10, double w01, double w11) {
        return w00 * data[i] + w10 * data[i + strideR] + w01 * data[i + strideDz] + w11 * data[i + strideDz + strideR];
    }

    /** NaN where the ball cannot come down through the cell. */
    public float cell(int thetaIndex, int dzIndex, int rIndex, int field) {
        return data[thetaIndex * strideTheta + dzIndex * strideDz + rIndex * strideR + field];
    }

    public int piece() {
        return piece;
    }

    public SurfaceGrid grid() {
        return grid;
    }

    public BallSpec ball() {
        return ball;
    }

    public AirSpec air() {
        return air;
    }

    /** Ball surface speed over launch speed. */
    public double spinRatio() {
        return spinRatio;
    }

    public double stepS() {
        return stepS;
    }

    /** The array itself, for the file writer: never modify it. */
    public float[] data() {
        return data;
    }

    /** A copy. */
    public double[] inputBlock() {
        return block.clone();
    }

    /** A copy. */
    public byte[] inputHashBytes() {
        return hash.clone();
    }

    /** The first 8 bytes of the hash, big-endian (logged). */
    public long inputHash() {
        long v = 0L;
        for (int i = 0; i < 8; i++) {
            v = (v << 8) | (hash[i] & 0xFFL);
        }
        return v;
    }

    /** CRC-32 of the data. */
    public int contentCrc() {
        return crc;
    }

    public int feasibleCells() {
        int n = 0;
        for (int i = F_VG; i < data.length; i += FIELDS) {
            if (data[i] == data[i]) {
                n++;
            }
        }
        return n;
    }
}
