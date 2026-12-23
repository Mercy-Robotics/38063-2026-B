package org.firstinspires.ftc.teamcode.logging;

/**
 * WPILib struct entries (AdvantageScope's 3D field reads poses only as these): the schema records, with WPILib's own schema
 * texts, and little-endian encoders into a caller's array. Each {@code put} returns the offset after what it wrote.
 */
public final class WpiStruct {
    private WpiStruct() {
    }

    public static final String TYPE_SCHEMA = "structschema";
    public static final String SCHEMA_PREFIX = "/.schema/struct:";

    /** Nested types before the types that use them. */
    public static final String[] NAMES = {"Translation2d", "Rotation2d", "Pose2d", "Translation3d", "Quaternion",
            "Rotation3d", "Pose3d"};
    /** For each of {@link #NAMES}. */
    public static final String[] SCHEMAS = {
            "double x;double y",
            "double value",
            "Translation2d translation;Rotation2d rotation",
            "double x;double y;double z",
            "double w;double x;double y;double z",
            "Quaternion q",
            "Translation3d translation;Rotation3d rotation"};

    /** The first this many of {@link #NAMES} cover {@code Pose2d} and {@code Translation3d}. */
    public static final int POSE2D_AND_TRANSLATION3D_SCHEMAS = 4;

    public static final int POSE2D_BYTES = 24;
    public static final int TRANSLATION3D_BYTES = 24;
    public static final int POSE3D_BYTES = 56;

    public static final String POSE2D = "struct:Pose2d";
    public static final String POSE3D = "struct:Pose3d";
    public static final String POSE3D_ARRAY = "struct:Pose3d[]";
    public static final String TRANSLATION3D_ARRAY = "struct:Translation3d[]";

    /** Null for a type this class does not know. */
    public static String schema(String name) {
        for (int i = 0; i < NAMES.length; i++) {
            if (NAMES[i].equals(name)) {
                return SCHEMAS[i];
            }
        }
        return null;
    }

    /** Starts every schema entry and writes its record at time 0. Returns the next free id. */
    public static int writeSchemas(WpilogWriter w, int firstId) {
        return writeSchemas(w, firstId, NAMES.length);
    }

    /** Only the first {@code count} of {@link #NAMES}. */
    public static int writeSchemas(WpilogWriter w, int firstId, int count) {
        int id = firstId;
        for (int i = 0; i < count; i++) {
            w.start(id, SCHEMA_PREFIX + NAMES[i], TYPE_SCHEMA, "", 0);
            w.appendString(id, 0, SCHEMAS[i]);
            id++;
        }
        return id;
    }

    public static int putPose2d(byte[] b, int off, double x, double y, double headingRad) {
        off = putDouble(b, off, x);
        off = putDouble(b, off, y);
        return putDouble(b, off, headingRad);
    }

    public static int putTranslation3d(byte[] b, int off, double x, double y, double z) {
        off = putDouble(b, off, x);
        off = putDouble(b, off, y);
        return putDouble(b, off, z);
    }

    /** Translation (m), then the quaternion. */
    public static int putPose3d(byte[] b, int off, double x, double y, double z, double qw, double qx, double qy,
                                double qz) {
        off = putTranslation3d(b, off, x, y, z);
        off = putDouble(b, off, qw);
        off = putDouble(b, off, qx);
        off = putDouble(b, off, qy);
        return putDouble(b, off, qz);
    }

    public static int putDouble(byte[] b, int off, double v) {
        long bits = Double.doubleToRawLongBits(v);
        for (int i = 0; i < 8; i++) {
            b[off + i] = (byte) (bits >>> (8 * i));
        }
        return off + 8;
    }

    public static double getDouble(byte[] b, int off) {
        long bits = 0;
        for (int i = 7; i >= 0; i--) {
            bits = (bits << 8) | (b[off + i] & 0xFFL);
        }
        return Double.longBitsToDouble(bits);
    }
}
