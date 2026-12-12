package org.firstinspires.ftc.teamcode.queenbee.logic.vision;

import org.firstinspires.ftc.teamcode.queenbee.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.FieldPoints;

/**
 * The HIVE AprilTags by HIVE state (decision 15). Tags are only on the CELL bottoms (36h11, 4 per CELL, IDs 30 to 45). Each HIVE
 * has two CELLs; one is UP and the other DOWN, and a tip swaps them, which moves every tag: the UP row is at 49.791 in high and
 * 13.104 in out from the pivot plane, the DOWN row at 35.522 in and 11.611 in out (team 38063 FieldGeometry, from the field CAD).
 * The Limelight's own field map cannot follow that, so the code uses this map with the HIVE state it assumes.
 * <p>
 * Numbering (manual 9.9): red rear CELL 30-33, red audience 34-37, blue audience 38-41, blue rear 42-45. Tag centers sit -6.5,
 * -2.75, 2.75, and 6.5 in along the sticker in ID order, toward +x for the audience CELLs and -x for the rear CELLs. The BLUE
 * HIVE is the half-turn image of the RED one, so a BLUE tag is the image of the RED tag with the same index on the matching
 * CELL. {@code audienceSideUp} is in the RED frame, as in {@link FieldPoints#upCellAim}: for BLUE it means the blue REAR CELL.
 * Field frame, inches. Pure Java.
 */
public final class TagMap {
    private TagMap() {
    }

    public static final double UP_ROW_OUT_IN = FieldPoints.UP_CELL_TAG_ROW_OUT_IN;
    public static final double UP_ROW_Z_IN = 49.791;
    public static final double DOWN_ROW_OUT_IN = 11.611;
    public static final double DOWN_ROW_Z_IN = 35.522;
    private static final double[] OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    public static final int RED_REAR_BASE = 30;
    public static final int RED_AUDIENCE_BASE = 34;
    public static final int BLUE_AUDIENCE_BASE = 38;
    public static final int BLUE_REAR_BASE = 42;

    /** True for a tag on this alliance's own HIVE (the own-alliance ID filter). */
    public static boolean ownTag(int id, Alliance a) {
        return a == Alliance.RED ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
    }

    /**
     * For an own tag: true if its CELL is the RED-frame audience-side CELL (red audience, or blue rear), false for the other CELL.
     * Throws for a tag that is not own.
     */
    public static boolean onAudienceSideCell(int id, Alliance a) {
        if (!ownTag(id, a)) {
            throw new IllegalArgumentException("not an own tag: " + id);
        }
        if (a == Alliance.RED) {
            return id >= RED_AUDIENCE_BASE;
        }
        return id >= BLUE_REAR_BASE;
    }

    /** True for a tag on the own UP CELL (the aim trim uses only these). */
    public static boolean ownUpCellTag(int id, Alliance a, boolean audienceSideUp) {
        return ownTag(id, a) && onAudienceSideCell(id, a) == audienceSideUp;
    }

    /** Index 0 to 3 of a tag on its sticker (ID order). */
    static int index(int id) {
        return (id - RED_REAR_BASE) % 4;
    }

    /**
     * Field position {x, y, z} (in) of an own tag for the HIVE state: its CELL's row is the UP row if that CELL is up, else the
     * DOWN row. Throws for a tag that is not own.
     */
    public static double[] position(int id, Alliance a, boolean audienceSideUp) {
        boolean audienceCell = onAudienceSideCell(id, a);
        boolean up = audienceCell == audienceSideUp;
        double out = up ? UP_ROW_OUT_IN : DOWN_ROW_OUT_IN;
        double z = up ? UP_ROW_Z_IN : DOWN_ROW_Z_IN;
        double sign = audienceCell ? 1.0 : -1.0;
        double redX = FieldPoints.RED_HIVE_AXIS_X_IN + sign * OFFSETS_IN[index(id)];
        double redY = FieldPoints.CENTER_IN - sign * out;
        return new double[]{a.fromRedX(redX, FieldPoints.SIZE_IN), a.fromRedY(redY, FieldPoints.SIZE_IN), z};
    }
}
