package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.BallType;

/** The FLOWER top ring as a NECTAR lob target, and the G410 check that a HIVE shot does not drop into a FLOWER. */
public final class FlowerTarget {
    /** FLOWER indices; the target id is {@link #ID_BASE} + index. */
    public static final int RED_WALL = 0;
    public static final int REAR = 1;
    public static final int BLUE_WALL = 2;
    public static final int AUDIENCE = 3;
    public static final int COUNT = 4;
    public static final int ID_BASE = 100;

    /** Axes in frame F, in index order. */
    private static final double[] AXIS_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    private static final double[] AXIS_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
    /** Unit direction from each axis toward its wall (the backstop side). */
    private static final double[] WALL_X = {-1.0, 0.0, 1.0, 0.0};
    private static final double[] WALL_Y = {0.0, 1.0, 0.0, -1.0};

    private static final boolean RING_DEPTH_MEASURED = !unmeasured("flower.topRingDepth");

    private FlowerTarget() {
    }

    /** True once {@code flower.topRingDepth} is out of {@code FieldConfig}'s unmeasured list. */
    public static boolean ringDepthMeasured() {
        return RING_DEPTH_MEASURED;
    }

    /** Fills the lob target of a FLOWER. False (and cleared) for a bad index or with the lob disabled. */
    public static boolean target(int index, ShotParams p, ShotTarget out) {
        out.clear();
        if (index < 0 || index >= COUNT || !p.flowerLobEnabled) {
            return false;
        }
        double ax = AXIS_X[index];
        double ay = AXIS_Y[index];
        double top = FieldConfig.FLOWER_TOP_RING_TOP_M;
        out.kind = ShotTarget.KIND_FLOWER_TOP;
        out.id = ID_BASE + index;
        out.origin.set(ax, ay, top);
        out.aim.set(ax + p.lobAimLongM * WALL_X[index], ay + p.lobAimLongM * WALL_Y[index], top);
        out.normal.set(0.0, 0.0, 1.0);
        out.widthAxis.set(-WALL_Y[index], WALL_X[index], 0.0);
        out.heightAxis.set(WALL_X[index], WALL_Y[index], 0.0);
        out.ringRadiusM = 0.5 * FieldConfig.FLOWER_TOP_OPENING_M;
        out.ringTopZM = top;
        out.ringDepthM = FieldConfig.FLOWER_TOP_RING_DEPTH_M;
        out.approachLimitRad = Math.PI;
        out.descentMinRad = p.lobDescentMinRad;
        out.descentMaxRad = 0.5 * Math.PI;
        out.betaMinRad = p.lobDescentMinRad; // the opening is level, so the entry angle is the descent
        out.arriveMaxMps = p.arriveMaxMps;
        out.valid = true;
        return true;
    }

    /**
     * True when a locked NECTAR (or untyped) arc comes down close to a FLOWER axis. {@code arcXyz} holds {@code points}
     * (x, y, z) triples.
     */
    public static boolean pathConflict(float[] arcXyz, int points, BallType piece, boolean unlocked, ShotParams p) {
        if (unlocked || piece == BallType.POLLEN) {
            return false;
        }
        double r2 = p.flowerPathRadiusM * p.flowerPathRadiusM;
        for (int i = 1; i < points; i++) {
            int o = 3 * i;
            double z = arcXyz[o + 2];
            if (!(z < arcXyz[o - 1]) || !(z < p.flowerPathZM)) {
                continue;
            }
            double x = arcXyz[o];
            double y = arcXyz[o + 1];
            for (int k = 0; k < COUNT; k++) {
                double dx = x - AXIS_X[k];
                double dy = y - AXIS_Y[k];
                if (dx * dx + dy * dy < r2) {
                    return true;
                }
            }
        }
        return false;
    }

    private static boolean unmeasured(String key) {
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            if (key.equals(FieldConfig.unmeasuredKey(i))) {
                return true;
            }
        }
        return false;
    }
}
