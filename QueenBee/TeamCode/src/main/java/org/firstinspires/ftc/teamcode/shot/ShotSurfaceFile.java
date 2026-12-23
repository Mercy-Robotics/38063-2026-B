package org.firstinspires.ftc.teamcode.shot;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Arrays;

/**
 * The committed shot-surface files. Little-endian: the 8-byte magic; int format version, builder version, and piece;
 * the R, dz, and theta axes (double start, double step, int count); int block length and the block's doubles; the
 * block's SHA-256; int CRC-32 of the data, int float count, and the float32 data. {@link #read} checks every part and
 * throws a {@link FormatException} on any mismatch.
 */
public final class ShotSurfaceFile {
    private static final byte[] MAGIC = {'Q', 'B', 'S', 'H', 'O', 'T', '1', 0};
    public static final int MAGIC_BYTES = 8;
    public static final int FORMAT_VERSION = 1;
    /** Bump with any change to {@code ShotSurfaceBuilder}'s math. */
    public static final int BUILDER_VERSION = 1;
    /** Bytes before the input block. */
    public static final int FIXED_HEADER_BYTES = 84;
    public static final int HASH_BYTES = 32;

    /** Under {@code TeamCode/src/main/assets}. */
    public static final String ASSET_DIR = "queenbee";
    public static final String POLLEN_ASSET = "shot-pollen.bin";
    public static final String NECTAR_ASSET = "shot-nectar.bin";
    public static final String LOB_ASSET = "shot-lob.bin";

    private ShotSurfaceFile() {
    }

    public static final class FormatException extends IOException {
        public FormatException(String message) {
            super(message);
        }
    }

    /** A checked file, before a surface is made. */
    public static final class Contents {
        public int formatVersion;
        public int builderVersion;
        public int piece;
        public double[] block;
        public byte[] inputHash;
        public int contentCrc;
        public float[] data;

        public SurfaceGrid grid() {
            return SurfaceGrid.fromBlock(block, ShotSurface.B_GRID);
        }
    }

    public static long sizeBytes(ShotSurface s) {
        return FIXED_HEADER_BYTES + 8L * ShotSurface.BLOCK_SIZE + HASH_BYTES + 4 + 4
                + 4L * s.grid().cells() * ShotSurface.FIELDS;
    }

    /** Does not close the stream. */
    public static void write(ShotSurface s, OutputStream out) throws IOException {
        double[] block = s.inputBlock();
        SurfaceGrid g = s.grid();
        float[] data = s.data();
        byte[] buf = new byte[1 << 16];
        int n = MAGIC.length;
        System.arraycopy(MAGIC, 0, buf, 0, n);
        n = putInt(buf, n, FORMAT_VERSION);
        n = putInt(buf, n, BUILDER_VERSION);
        n = putInt(buf, n, s.piece());
        n = putAxis(buf, n, g.rStartM, g.rStepM, g.rCount);
        n = putAxis(buf, n, g.dzStartM, g.dzStepM, g.dzCount);
        n = putAxis(buf, n, g.thetaStartRad, g.thetaStepRad, g.thetaCount);
        n = putInt(buf, n, block.length);
        for (double v : block) {
            n = putLong(buf, n, Double.doubleToRawLongBits(v));
        }
        byte[] hash = s.inputHashBytes();
        System.arraycopy(hash, 0, buf, n, hash.length);
        n += hash.length;
        n = putInt(buf, n, s.contentCrc());
        n = putInt(buf, n, data.length);
        for (float f : data) {
            if (n + 4 > buf.length) {
                out.write(buf, 0, n);
                n = 0;
            }
            n = putInt(buf, n, Float.floatToRawIntBits(f));
        }
        out.write(buf, 0, n);
        out.flush();
    }

    public static byte[] toBytes(ShotSurface s) throws IOException {
        ByteArrayOutputStream bo = new ByteArrayOutputStream((int) sizeBytes(s));
        write(s, bo);
        return bo.toByteArray();
    }

    public static Contents read(InputStream in) throws IOException {
        DataInputStream din = new DataInputStream(in);
        byte[] head = new byte[FIXED_HEADER_BYTES];
        readFully(din, head, "header");
        for (int i = 0; i < MAGIC.length; i++) {
            if (head[i] != MAGIC[i]) {
                throw new FormatException("not a shot surface (bad magic)");
            }
        }
        Contents c = new Contents();
        int p = MAGIC.length;
        c.formatVersion = getInt(head, p);
        c.builderVersion = getInt(head, p + 4);
        c.piece = getInt(head, p + 8);
        if (c.formatVersion != FORMAT_VERSION) {
            throw new FormatException("format version " + c.formatVersion + ", this code reads " + FORMAT_VERSION);
        }
        if (c.builderVersion != BUILDER_VERSION) {
            throw new FormatException("builder version " + c.builderVersion + ", this code reads " + BUILDER_VERSION);
        }
        if (c.piece != ShotParams.POLLEN && c.piece != ShotParams.NECTAR) {
            throw new FormatException("unknown piece " + c.piece);
        }
        int axes = p + 12;
        int blockLen = getInt(head, FIXED_HEADER_BYTES - 4);
        if (blockLen != ShotSurface.BLOCK_SIZE) {
            throw new FormatException("input block of " + blockLen + " values, this code reads " + ShotSurface.BLOCK_SIZE);
        }
        byte[] blockBytes = new byte[8 * blockLen + HASH_BYTES + 8];
        readFully(din, blockBytes, "input block");
        c.block = new double[blockLen];
        for (int i = 0; i < blockLen; i++) {
            c.block[i] = Double.longBitsToDouble(getLong(blockBytes, 8 * i));
        }
        if (c.block[ShotSurface.B_VERSION] != ShotSurface.BLOCK_VERSION) {
            throw new FormatException("input-block version " + c.block[ShotSurface.B_VERSION] + ", this code reads "
                    + ShotSurface.BLOCK_VERSION);
        }
        if (c.block[ShotSurface.B_PIECE] != c.piece) {
            throw new FormatException("the header piece and the block piece differ");
        }
        SurfaceGrid g;
        try {
            g = c.grid();
        } catch (IllegalArgumentException e) {
            throw new FormatException("bad grid in the input block: " + e.getMessage());
        }
        if (!axisMatches(head, axes, g.rStartM, g.rStepM, g.rCount)
                || !axisMatches(head, axes + 20, g.dzStartM, g.dzStepM, g.dzCount)
                || !axisMatches(head, axes + 40, g.thetaStartRad, g.thetaStepRad, g.thetaCount)) {
            throw new FormatException("the header grids and the input-block grids differ");
        }
        int q = 8 * blockLen;
        c.inputHash = Arrays.copyOfRange(blockBytes, q, q + HASH_BYTES);
        if (!Arrays.equals(c.inputHash, ShotSurface.sha256(c.block))) {
            throw new FormatException("inputHash is not the SHA-256 of the stored input block");
        }
        c.contentCrc = getInt(blockBytes, q + HASH_BYTES);
        int count = getInt(blockBytes, q + HASH_BYTES + 4);
        long want = (long) g.cells() * ShotSurface.FIELDS;
        if (count != want) {
            throw new FormatException("data of " + count + " floats, the grid needs " + want);
        }
        c.data = new float[count];
        byte[] buf = new byte[1 << 16];
        int i = 0;
        while (i < count) {
            int chunk = Math.min(buf.length / 4, count - i);
            readFully(din, buf, chunk * 4, "data");
            for (int k = 0; k < chunk; k++) {
                c.data[i + k] = Float.intBitsToFloat(getInt(buf, 4 * k));
            }
            i += chunk;
        }
        if (din.read() != -1) {
            throw new FormatException("bytes after the data");
        }
        if (ShotSurface.crc32(c.data) != c.contentCrc) {
            throw new FormatException("contentCrc does not match the data");
        }
        return c;
    }

    /**
     * Makes the surface from the stored inputs, never the live ones. {@code like} gives the ball fields the file does
     * not hold (type, inertia, and spreads).
     */
    public static ShotSurface toSurface(Contents c, BallSpec like) throws FormatException {
        double[] b = c.block;
        BallSpec ball = new BallSpec(like.type, b[ShotSurface.B_DIAMETER], b[ShotSurface.B_MASS], like.inertiaFactor,
                b[ShotSurface.B_CD], b[ShotSurface.B_CL_SCALE], b[ShotSurface.B_SPIN_DECAY], like.massSdKg,
                like.diameterSdM);
        AirSpec air = new AirSpec(b[ShotSurface.B_RHO], b[ShotSurface.B_G]);
        ShotSurface s = new ShotSurface(c.piece, c.grid(), ball, air, b[ShotSurface.B_SPIN_RATIO], b[ShotSurface.B_STEP],
                c.data);
        if (!Arrays.equals(s.inputHashBytes(), c.inputHash)) {
            throw new FormatException("the stored input block does not rebuild the stored hash");
        }
        if (s.contentCrc() != c.contentCrc) {
            throw new FormatException("contentCrc does not match the data");
        }
        return s;
    }

    public static String assetName(int slot) {
        switch (slot) {
            case ShotSurfaceRebuild.SLOT_POLLEN:
                return POLLEN_ASSET;
            case ShotSurfaceRebuild.SLOT_NECTAR:
                return NECTAR_ASSET;
            case ShotSurfaceRebuild.SLOT_LOB:
                return LOB_ASSET;
            default:
                throw new IllegalArgumentException("no surface slot " + slot);
        }
    }

    private static void readFully(DataInputStream in, byte[] b, String what) throws IOException {
        readFully(in, b, b.length, what);
    }

    private static void readFully(DataInputStream in, byte[] b, int len, String what) throws IOException {
        try {
            in.readFully(b, 0, len);
        } catch (EOFException e) {
            throw new FormatException("file ends inside the " + what);
        }
    }

    private static boolean axisMatches(byte[] h, int o, double start, double step, int count) {
        return Double.doubleToRawLongBits(start) == getLong(h, o) && Double.doubleToRawLongBits(step) == getLong(h, o + 8)
                && count == getInt(h, o + 16);
    }

    private static int putAxis(byte[] b, int o, double start, double step, int count) {
        o = putLong(b, o, Double.doubleToRawLongBits(start));
        o = putLong(b, o, Double.doubleToRawLongBits(step));
        return putInt(b, o, count);
    }

    private static int putInt(byte[] b, int o, int v) {
        b[o] = (byte) v;
        b[o + 1] = (byte) (v >>> 8);
        b[o + 2] = (byte) (v >>> 16);
        b[o + 3] = (byte) (v >>> 24);
        return o + 4;
    }

    private static int putLong(byte[] b, int o, long v) {
        for (int k = 0; k < 8; k++) {
            b[o + k] = (byte) (v >>> (8 * k));
        }
        return o + 8;
    }

    static int getInt(byte[] b, int o) {
        return (b[o] & 0xFF) | (b[o + 1] & 0xFF) << 8 | (b[o + 2] & 0xFF) << 16 | (b[o + 3] & 0xFF) << 24;
    }

    static long getLong(byte[] b, int o) {
        long v = 0;
        for (int k = 7; k >= 0; k--) {
            v = (v << 8) | (b[o + k] & 0xFFL);
        }
        return v;
    }
}
