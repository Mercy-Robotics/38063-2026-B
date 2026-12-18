package org.firstinspires.ftc.teamcode.logging;

/**
 * WPILib struct entries for AdvantageScope (SIM-3D-DESIGN 3.4): the schema records and the little-endian encoders for
 * the geometry types the sim view writes. AdvantageScope's 3D field reads poses only as these structs, never as plain
 * {@code double[]}.
 * <p>
 * A struct entry has the type {@code struct:<Name>} (one value) or {@code struct:<Name>[]} (the values back to back);
 * each struct type, and every type nested in it, needs one {@code /.schema/struct:<Name>} entry of type
 * {@code structschema} whose single record is the schema text. The schema texts are WPILib's own (wpimath
 * {@code geometry/struct}), so AdvantageScope and WPILib's readers decode them with no custom setup.
 * <p>
 * Main code since the hub writer (docs/SIM-VIEW.md 6): the sim view and the robot's input log share this one copy. The
 * encoders write into a caller's array and allocate nothing.
 */
public final class WpiStruct {
    private WpiStruct() {
    }

    public static final String TYPE_SCHEMA = "structschema";
    public static final String SCHEMA_PREFIX = "/.schema/struct:";

    /** The struct type names, nested types before the types that use them. */
    public static final String[] NAMES = {"Translation2d", "Rotation2d", "Pose2d", "Translation3d", "Quaternion",
            "Rotation3d", "Pose3d"};
    /** WPILib's schema text for each of {@link #NAMES}, in the same order. */
    public static final String[] SCHEMAS = {
            "double x;double y",
            "double value",
            "Translation2d translation;Rotation2d rotation",
            "double x;double y;double z",
            "double w;double x;double y;double z",
            "Quaternion q",
            "Translation3d translation;Rotation3d rotation"};

    /**
     * The first this many of {@link #NAMES} (Translation2d, Rotation2d, Pose2d, Translation3d): every schema a
     * {@code struct:Pose2d} and a {@code struct:Translation3d[]} entry need (the robot log writes only those).
     */
    public static final int POSE2D_AND_TRANSLATION3D_SCHEMAS = 4;

    /** Encoded sizes, bytes. */
    public static final int POSE2D_BYTES = 24;
    public static final int TRANSLATION3D_BYTES = 24;
    public static final int POSE3D_BYTES = 56;

    public static final String POSE2D = "struct:Pose2d";
    public static final String POSE3D = "struct:Pose3d";
    public static final String POSE3D_ARRAY = "struct:Pose3d[]";
    public static final String TRANSLATION3D_ARRAY = "struct:Translation3d[]";

    /** The schema text of a struct type name, or null for one this class does not know. */
    public static String schema(String name) {
        for (int i = 0; i < NAMES.length; i++) {
            if (NAMES[i].equals(name)) {
                return SCHEMAS[i];
            }
        }
        return null;
    }

    /**
     * Starts the schema entries with ids {@code firstId} to {@code firstId + NAMES.length - 1} and writes each schema
     * record at time 0. Returns the next free id.
     */
    public static int writeSchemas(WpilogWriter w, int firstId) {
        return writeSchemas(w, firstId, NAMES.length);
    }

    /** As {@link #writeSchemas(WpilogWriter, int)} for the first {@code count} of {@link #NAMES} only. */
    public static int writeSchemas(WpilogWriter w, int firstId, int count) {
        int id = firstId;
        for (int i = 0; i < count; i++) {
            w.start(id, SCHEMA_PREFIX + NAMES[i], TYPE_SCHEMA, "", 0);
            w.appendString(id, 0, SCHEMAS[i]);
            id++;
        }
        return id;
    }

    // ------------------------------------------------------------------------------------------------ encoders

    /** Writes a Pose2d (x, y m; heading rad) at {@code off}; returns the offset after it. */
    public static int putPose2d(byte[] b, int off, double x, double y, double headingRad) {
        off = putDouble(b, off, x);
        off = putDouble(b, off, y);
        return putDouble(b, off, headingRad);
    }

    /** Writes a Translation3d (m) at {@code off}; returns the offset after it. */
    public static int putTranslation3d(byte[] b, int off, double x, double y, double z) {
        off = putDouble(b, off, x);
        off = putDouble(b, off, y);
        return putDouble(b, off, z);
    }

    /** Writes a Pose3d: translation (m), then the rotation's quaternion (w, x, y, z); returns the offset after it. */
    public static int putPose3d(byte[] b, int off, double x, double y, double z, double qw, double qx, double qy,
                                double qz) {
        off = putTranslation3d(b, off, x, y, z);
        off = putDouble(b, off, qw);
        off = putDouble(b, off, qx);
        off = putDouble(b, off, qy);
        return putDouble(b, off, qz);
    }

    /** Writes one little-endian IEEE double; returns the offset after it. */
    public static int putDouble(byte[] b, int off, double v) {
        long bits = Double.doubleToRawLongBits(v);
        for (int i = 0; i < 8; i++) {
            b[off + i] = (byte) (bits >>> (8 * i));
        }
        return off + 8;
    }

    /** Reads one little-endian IEEE double. */
    public static double getDouble(byte[] b, int off) {
        long bits = 0;
        for (int i = 7; i >= 0; i--) {
            bits = (bits << 8) | (b[off + i] & 0xFFL);
        }
        return Double.longBitsToDouble(bits);
    }
}
