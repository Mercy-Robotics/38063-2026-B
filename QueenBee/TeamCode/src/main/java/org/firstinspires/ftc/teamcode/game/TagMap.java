package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * The 16 HIVE AprilTags (36h11, IDs 30 to 45, 4 per CELL) in each tilt state. The tags ride the HIVE, so a TIP swaps
 * the up and down rows of both CELLs and flips the face normals' y; the Limelight's own field map cannot follow that.
 * Field frame F, meters. The numbers come from {@link FieldConfig}. VERIFY the ID order on the sticker: no source gives
 * it.
 */
public final class TagMap {
    private TagMap() {
    }

    public static final int ID_MIN = FieldConfig.TAG_ID_FIRST_RED_REAR;
    public static final int COUNT = 16;
    public static final int ID_MAX = ID_MIN + COUNT - 1;

    public static final int HIVE_RED = 0;
    public static final int HIVE_BLUE = 1;
    public static final int CELL_AUDIENCE = 0;
    public static final int CELL_REAR = 1;
    /** Not a HIVE tag. */
    public static final int NONE = -1;

    private static final double S = FieldConfig.FIELD_SIZE_M;
    private static final double TILT_RAD = FieldConfig.HIVE_TAG_FACE_TILT_RAD;

    /** Centers by (id - ID_MIN) * 3, one table per state of the tag's own HIVE. */
    private static final double[] CENTER_AUD_UP = new double[COUNT * 3];
    private static final double[] CENTER_REAR_UP = new double[COUNT * 3];
    private static final int[] HIVE = new int[COUNT];
    private static final int[] CELL = new int[COUNT];

    static {
        for (int k = 0; k < COUNT; k++) {
            int id = ID_MIN + k;
            HIVE[k] = id < FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE ? HIVE_RED : HIVE_BLUE;
            CELL[k] = (id >= FieldConfig.TAG_ID_FIRST_RED_AUDIENCE && id < FieldConfig.TAG_ID_FIRST_BLUE_REAR)
                    ? CELL_AUDIENCE : CELL_REAR;
            fill(k, true, CENTER_AUD_UP);
            fill(k, false, CENTER_REAR_UP);
        }
    }

    private static void fill(int k, boolean audUp, double[] table) {
        boolean audienceCell = CELL[k] == CELL_AUDIENCE;
        boolean up = audienceCell == audUp;
        double out = up ? FieldConfig.HIVE_TAG_ROW_UP_OUT_M : FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M;
        double z = up ? FieldConfig.HIVE_TAG_ROW_UP_Z_M : FieldConfig.HIVE_TAG_ROW_DOWN_Z_M;
        double rowX = HIVE[k] == HIVE_RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        double sign = audienceCell ? 1.0 : -1.0;
        table[3 * k] = rowX + sign * offsetAlongM(indexOnSticker(ID_MIN + k));
        table[3 * k + 1] = 0.5 * S - sign * out;
        table[3 * k + 2] = z;
    }

    /** Along the sticker in ID order: -outer, -inner, +inner, +outer. */
    static double offsetAlongM(int index) {
        switch (index) {
            case 0:
                return -FieldConfig.TAG_OFFSET_ALONG_OUTER_M;
            case 1:
                return -FieldConfig.TAG_OFFSET_ALONG_INNER_M;
            case 2:
                return FieldConfig.TAG_OFFSET_ALONG_INNER_M;
            default:
                return FieldConfig.TAG_OFFSET_ALONG_OUTER_M;
        }
    }

    public static boolean valid(int id) {
        return id >= ID_MIN && id <= ID_MAX;
    }

    public static int hiveOf(int id) {
        return valid(id) ? HIVE[id - ID_MIN] : NONE;
    }

    public static int cellOf(int id) {
        return valid(id) ? CELL[id - ID_MIN] : NONE;
    }

    public static int indexOnSticker(int id) {
        return valid(id) ? (id - ID_MIN) % 4 : NONE;
    }

    /** The {@code PoseState.fixTagMask} bit; 0 for an unknown ID. */
    public static int bit(int id) {
        return valid(id) ? 1 << (id - ID_MIN) : 0;
    }

    /** True if the tag's CELL is the raised one when its HIVE is in state {@code audUp}. */
    public static boolean isUpCell(int id, boolean audUp) {
        int c = cellOf(id);
        return c != NONE && (c == CELL_AUDIENCE) == audUp;
    }

    public static boolean ownTag(int id, Alliance a) {
        int h = hiveOf(id);
        return h != NONE && (h == HIVE_RED) == (a == Alliance.RED);
    }

    /** The tag center with its HIVE in state {@code audUp}. False (and {@code out3} untouched) for an unknown ID. */
    public static boolean center(int id, boolean audUp, double[] out3) {
        if (!valid(id)) {
            return false;
        }
        double[] t = audUp ? CENTER_AUD_UP : CENTER_REAR_UP;
        int k = 3 * (id - ID_MIN);
        out3[0] = t[k];
        out3[1] = t[k + 1];
        out3[2] = t[k + 2];
        return true;
    }

    /** The outward face normal, tilted from straight down toward the raised CELL's side. False for an unknown ID. */
    public static boolean normal(int id, boolean audUp, double[] out3) {
        if (!valid(id)) {
            return false;
        }
        normalForTilt(TILT_RAD, audUp, out3);
        return true;
    }

    /** Tilt in radians from straight down. */
    static void normalForTilt(double tiltRad, boolean audUp, double[] out3) {
        double s = StrictMath.sin(tiltRad);
        out3[0] = 0.0;
        out3[1] = audUp ? -s : s;
        out3[2] = -StrictMath.cos(tiltRad);
    }

    public static double sigmaMapM(int id, double tunedSigmaMapM) {
        return valid(id) ? tunedSigmaMapM : Double.NaN;
    }
}
