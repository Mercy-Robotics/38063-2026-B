package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The 16 HIVE AprilTags in each tilt state (LOCALIZATION.md 8.1; M3-PLAN.md G5). Tags are only on the CELL bottoms
 * (36h11, 4 per CELL, IDs 30 to 45, Competition Manual TU13 9.9) and ride the HIVE, so a TIP moves every tag of that HIVE:
 * each HIVE rests either AUD UP (its audience CELL raised, its rear CELL lowered) or REAR UP. The Limelight's own field
 * map cannot follow that, so the tag solve uses this map with the state {@code HiveModel} believes.
 * <p>
 * Every number comes from {@link FieldConfig} (data/field.json: game-manual values and [MEASURE] defaults; FieldLab's
 * row fit replaces the defaults when it exists, M2 G9). Team field frame F, meters: origin at the red alliance wall and
 * audience wall corner, +x toward blue, +y away from the audience, +z up from the tile top.
 * <ul>
 *   <li>Numbering ({@code tag.idFirst}): red rear 30 to 33, red audience 34 to 37, blue audience 38 to 41, blue rear 42
 *       to 45. The order inside a group is not in any source [VERIFY FL-LOC-5, KB-38].</li>
 *   <li>A CELL's tag row: x = its HIVE's center x ({@code hive.redCenterX}, {@code hive.blueCenterX}) plus the offset
 *       along the sticker in ID order (-outer, -inner, +inner, +outer; {@code tag.offsetAlong}), toward +x on audience
 *       CELLs and -x on rear CELLs; y = S/2 minus (audience) or plus (rear) the row's distance out from the pivot plane;
 *       z the row's height. The UP row and the DOWN row each have their own out and z ({@code hive.tagRowUp},
 *       {@code hive.tagRowDown}).</li>
 *   <li>Face normal: tilted {@code hive.tagFaceTilt} from straight down, toward the raised CELL's side (the same for both
 *       CELLs of a HIVE; [MEASURE], default 0: straight down). A TIP swaps UP and DOWN for both CELLs of that HIVE and
 *       flips both normals' y sign.</li>
 *   <li>With the defaults the BLUE HIVE is the half-turn image of the RED one: blue audience tag 38 + i is the image of
 *       red rear tag 30 + i, and a blue HIVE AUD UP is the image of the red HIVE REAR UP.</li>
 * </ul>
 * Per-tag FieldLab overrides wait for FL-LOC-5 data (G7). Pure Java; every lookup is allocation-free (the tables are
 * built once at class load). There is no inch API.
 */
@PortedFrom("skeleton:logic/vision/TagMap.java")
public final class TagMap {
    private TagMap() {
    }

    /** The first and last HIVE tag ID and the count (Competition Manual TU13 9.9). */
    public static final int ID_MIN = FieldConfig.TAG_ID_FIRST_RED_REAR;
    public static final int COUNT = 16;
    public static final int ID_MAX = ID_MIN + COUNT - 1;

    /** {@link #hiveOf} answers. */
    public static final int HIVE_RED = 0;
    public static final int HIVE_BLUE = 1;
    /** {@link #cellOf} answers. */
    public static final int CELL_AUDIENCE = 0;
    public static final int CELL_REAR = 1;
    /** Not a HIVE tag. */
    public static final int NONE = -1;

    private static final double S = FieldConfig.FIELD_SIZE_M;
    private static final double TILT_RAD = FieldConfig.HIVE_TAG_FACE_TILT_RAD;

    /** Centers by tag index (id - ID_MIN) times 3, one table per HIVE state of the tag's own HIVE. */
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

    /** The offset along the sticker of index 0 to 3 (ID order): -outer, -inner, +inner, +outer (m). */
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

    /** True for a HIVE tag ID (30 to 45). */
    public static boolean valid(int id) {
        return id >= ID_MIN && id <= ID_MAX;
    }

    /** {@link #HIVE_RED} or {@link #HIVE_BLUE}; {@link #NONE} for an unknown ID. */
    public static int hiveOf(int id) {
        return valid(id) ? HIVE[id - ID_MIN] : NONE;
    }

    /** {@link #CELL_AUDIENCE} or {@link #CELL_REAR}; {@link #NONE} for an unknown ID. */
    public static int cellOf(int id) {
        return valid(id) ? CELL[id - ID_MIN] : NONE;
    }

    /** Index 0 to 3 of a tag on its sticker (ID order); {@link #NONE} for an unknown ID. */
    public static int indexOnSticker(int id) {
        return valid(id) ? (id - ID_MIN) % 4 : NONE;
    }

    /** The {@code PoseState.fixTagMask} bit of a tag (bit id - 30); 0 for an unknown ID. */
    public static int bit(int id) {
        return valid(id) ? 1 << (id - ID_MIN) : 0;
    }

    /**
     * True if the tag's CELL is the raised one when its own HIVE is in state {@code audUp} (AUD UP when true, REAR UP when
     * false). False for an unknown ID.
     */
    public static boolean isUpCell(int id, boolean audUp) {
        int c = cellOf(id);
        return c != NONE && (c == CELL_AUDIENCE) == audUp;
    }

    /** True for a tag on this alliance's own HIVE (the red HIVE holds 30 to 37, the blue one 38 to 45). */
    public static boolean ownTag(int id, Alliance a) {
        int h = hiveOf(id);
        return h != NONE && (h == HIVE_RED) == (a == Alliance.RED);
    }

    /**
     * The tag center in frame F (m) with its HIVE in state {@code audUp}, into {@code out3} = {x, y, z}. Returns false
     * (and leaves {@code out3} alone) for an unknown ID.
     */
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

    /**
     * The tag's outward face normal in frame F (a unit vector) with its HIVE in state {@code audUp}, into {@code out3}:
     * tilted {@code hive.tagFaceTilt} from straight down toward the raised CELL's side (-y when AUD UP, +y when REAR UP).
     * Returns false (and leaves {@code out3} alone) for an unknown ID.
     */
    public static boolean normal(int id, boolean audUp, double[] out3) {
        if (!valid(id)) {
            return false;
        }
        normalForTilt(TILT_RAD, audUp, out3);
        return true;
    }

    /** The face normal for a face tilt (rad from straight down) and a state (the one rule; tests use other tilts). */
    static void normalForTilt(double tiltRad, boolean audUp, double[] out3) {
        double s = StrictMath.sin(tiltRad);
        out3[0] = 0.0;
        out3[1] = audUp ? -s : s;
        out3[2] = -StrictMath.cos(tiltRad);
    }

    /**
     * The map uncertainty of a tag center (m, LOCALIZATION.md 8.1 {@code SIGMA_MAP}): the tuned value for every HIVE tag
     * until FieldLab measures tags one by one (G7, then the per-tag value goes here); NaN for an unknown ID.
     *
     * @param tunedSigmaMapM {@code QbTuning.Loc.SIGMA_MAP_MM} / 1000, read by the caller from the tuning view
     */
    public static double sigmaMapM(int id, double tunedSigmaMapM) {
        return valid(id) ? tunedSigmaMapM : Double.NaN;
    }
}
