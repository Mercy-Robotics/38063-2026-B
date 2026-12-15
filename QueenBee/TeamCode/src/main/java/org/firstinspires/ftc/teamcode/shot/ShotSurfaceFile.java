package org.firstinspires.ftc.teamcode.shot;

import java.io.DataInputStream;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;

/**
 * The shot-surface file format (SHOT-PHYSICS.md 8.3): {@code assets/queenbee/shot-pollen.bin}, {@code shot-nectar.bin},
 * and {@code shot-lob.bin}. Little-endian throughout:
 *
 * <pre>
 * offset  size        field
 * 0       8           magic "QBSHOT1" and a zero byte
 * 8       4           format version ({@link #FORMAT_VERSION})
 * 12      4           builder code version ({@link #BUILDER_VERSION})
 * 16      4           piece (ShotParams.POLLEN or NECTAR)
 * 20      3 x 20      the R, dz, and thetaG grids: start (double), step (double), count (int)
 * 80      4           input-block length n (ShotSurface.BLOCK_SIZE)
 * 84      8 n         the input block: every input value as a double, in ShotSurface's fixed order
 * ..      32          inputHash: SHA-256 of the input block (8-byte little-endian doubles)
 * ..      4           contentCrc: CRC-32 of the float data (4-byte little-endian floats)
 * ..      4           float count m (thetaCount x dzCount x rCount x ShotSurface.FIELDS)
 * ..      4 m         the data, float32, in the order [thetaG][dz][R][field]
 * </pre>
 *
 * The three grids are written for a reader that does not parse the block; the block carries them too (with the speed
 * sweep) and a read checks that both agree. {@link #read} checks the magic, the versions, the sizes, the hash of the
 * stored block, and the CRC of the data, and refuses the file with a {@link FormatException} on any mismatch; it never
 * boxes (one {@code float[]}). The stored input values are what the surface (and so the solver) uses: the loader builds
 * the surface from them, never from the live tunables (ARCHITECTURE.md 9.3).
 */
public final class ShotSurfaceFile {
    /** The magic, 8 bytes with the trailing zero ({@link #magic()} gives a copy). */
    private static final byte[] MAGIC = {'Q', 'B', 'S', 'H', 'O', 'T', '1', 0};
    /** Bytes of the magic. */
    public static final int MAGIC_BYTES = 8;
    /** The layout above. */
    public static final int FORMAT_VERSION = 1;
    /** The builder's code version: bump with any change to {@code ShotSurfaceBuilder}'s math (with the block version). */
    public static final int BUILDER_VERSION = 1;
    /** Bytes before the input block. */
    public static final int FIXED_HEADER_BYTES = 84;
    /** SHA-256 length. */
    public static final int HASH_BYTES = 32;

    /** The asset folder and names (under {@code TeamCode/src/main/assets}). */
    public static final String ASSET_DIR = "queenbee";
    public static final String POLLEN_ASSET = "shot-pollen.bin";
    public static final String NECTAR_ASSET = "shot-nectar.bin";
    public static final String LOB_ASSET = "shot-lob.bin";

    private ShotSurfaceFile() {
    }

    /** A file that is not a valid surface: bad magic, version, size, hash, or CRC. */
    public static final class FormatException extends IOException {
        public FormatException(String message) {
            super(message);
        }
    }

    /** What {@link #read} found: the header values and the data, before any surface is made. */
    public static final class Contents {
        public int formatVersion;
        public int builderVersion;
        public int piece;
        public double[] block;
        public byte[] inputHash;
        public int contentCrc;
        public float[] data;

        /** The grid stored in the block. */
        public SurfaceGrid grid() {
            return SurfaceGrid.fromBlock(block, ShotSurface.B_GRID);
        }
    }

    /** Total bytes of a file for this surface. */
    public static long sizeBytes(ShotSurface s) {
        return FIXED_HEADER_BYTES + 8L * ShotSurface.BLOCK_SIZE + HASH_BYTES + 4 + 4
                + 4L * s.grid().cells() * ShotSurface.FIELDS;
    }

    // ---------------------------------------------------------------------------------------------------------- write

    /** Writes a surface (the desktop writer and the tests). Does not close the stream. */
    public static void write(ShotSurface s, OutputStream out) throws IOException {
        double[] block = s.inputBlock();
        SurfaceGrid g = s.grid();
        float[] data = s.data();
        byte[] buf = new byte[1 << 16];
        int n = 0;
        System.arraycopy(MAGIC, 0, buf, 0, MAGIC.length);
        n += MAGIC.length;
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

    /** The whole file as bytes. */
    public static byte[] toBytes(ShotSurface s) throws IOException {
        java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream((int) sizeBytes(s));
        write(s, bo);
        return bo.toByteArray();
    }

    // ----------------------------------------------------------------------------------------------------------- read

    /**
     * Reads and checks a file. Refuses (throws {@link FormatException}) on a bad magic, an unknown format or builder
     * version, a block of the wrong length, grids that disagree with the block, a float count that does not match the
     * grid, a stored hash that is not the hash of the stored block, a CRC that does not match the data, a short file,
     * or bytes after the data. Does not close the stream.
     */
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
     * Makes the surface from checked contents and the stored input values: the diameter, mass, drag, lift scale, spin
     * decay, air density, gravity, spin ratio, and step come from the block; the fields the block does not hold (type,
     * inertia factor, spreads) come from {@code like}. Refuses when the rebuilt identity differs from the stored one.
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

    /** The asset name for a slot of {@link ShotSurfaceRebuild}. */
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

    // -------------------------------------------------------------------------------------------------------- helpers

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

    /** A copy of the 8 magic bytes. */
    public static byte[] magic() {
        return MAGIC.clone();
    }

    /** The magic as text ("QBSHOT1"). */
    public static String magicText() {
        return new String(MAGIC, 0, MAGIC_BYTES - 1, StandardCharsets.US_ASCII);
    }
}
