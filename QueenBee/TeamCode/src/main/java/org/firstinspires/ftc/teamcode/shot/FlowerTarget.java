package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The FLOWER top ring as a lob target and the FLOWER path check for HIVE shots (SHOT-PHYSICS.md 7.5; M4-PLAN.md G8,
 * G9).
 * <ul>
 *   <li><b>Lob target</b> ({@link #target}): the top ring as a cylinder of inner diameter {@code flower.topOpening}, its
 *       top face at {@code flower.topRingTop}, depth {@code flower.topRingDepth} ([MEASURE]; 0 = the thin-edge upper
 *       bound until measured), with the wall-side backstop ({@code flower.backstopHeight}). The axes come from
 *       {@code FieldConfig}. The aim point sits {@code LOB_AIM_LONG_M} from the axis toward the backstop (a long ball
 *       meets the backstop and drops in [VERIFY on the bench]). The lob seat (the dock pose that puts this ring in
 *       front of the turret) comes from {@code DockController} (M5); the shovel body is not an arc obstacle in M4
 *       [VERIFY SHOVEL-v2]. The pipes and the backstop are not modeled as obstacles until their size is measured.</li>
 *   <li><b>Lob readiness</b> ({@link #lobBlockSub}): the lob stays refused ({@code UNCALIBRATED}) while the ring depth
 *       is unmeasured ({@code RING_DEPTH}) or the bench gate is unrecorded ({@code LOB_BENCH}) (G8).</li>
 *   <li><b>FLOWER path conflict</b> ({@link #pathConflict}): before the G410 unlock, a NECTAR (or untyped) shot whose
 *       arc passes within {@code FLOWER_PATH_RADIUS_M} (0.15 m) horizontally of any FLOWER axis while descending below
 *       {@code FLOWER_PATH_Z_M} (0.70 m) is refused ({@code RULE_LOCK} / {@code FLOWER_PATH_CONFLICT}).</li>
 * </ul>
 * Pure Java, SI, field frame; allocation-free.
 */
public final class FlowerTarget {
    /** FLOWER indices (target id = {@link #ID_BASE} + index). */
    public static final int RED_WALL = 0;
    public static final int REAR = 1;
    public static final int BLUE_WALL = 2;
    public static final int AUDIENCE = 3;
    public static final int COUNT = 4;
    public static final int ID_BASE = 100;

    /** The FLOWER axes (x, y) in frame F, in index order, from {@code FieldConfig}. */
    private static final double[] AXIS_X = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
    private static final double[] AXIS_Y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
            FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
    /** The unit direction from each axis toward its wall (the backstop side). */
    private static final double[] WALL_X = {-1.0, 0.0, 1.0, 0.0};
    private static final double[] WALL_Y = {0.0, 1.0, 0.0, -1.0};

    private static final String RING_DEPTH_KEY = "flower.topRingDepth";
    private static final boolean RING_DEPTH_MEASURED = !unmeasured(RING_DEPTH_KEY);

    private FlowerTarget() {
    }

    /** The FLOWER axis x of an index (m). */
    public static double axisX(int index) {
        return AXIS_X[index];
    }

    /** The FLOWER axis y of an index (m). */
    public static double axisY(int index) {
        return AXIS_Y[index];
    }

    /** True once {@code flower.topRingDepth} is measured (it is not in {@code FieldConfig}'s unmeasured list). */
    public static boolean ringDepthMeasured() {
        return RING_DEPTH_MEASURED;
    }

    /**
     * The lob target for FLOWER {@code index} into {@code out}; false (cleared) for a bad index or while the lob is
     * switched off ({@code FLOWER_LOB_ENABLED}). The readiness and the G410 lock are separate ({@link #lobBlockSub},
     * {@code ShotRules}).
     */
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
        out.backstopHeightM = FieldConfig.FLOWER_BACKSTOP_HEIGHT_M;
        out.approachLimitRad = Math.PI;
        out.descentMinRad = p.lobDescentMinRad;
        out.descentMaxRad = 0.5 * Math.PI;
        out.betaMinRad = p.lobDescentMinRad; // the plane is horizontal: the entry angle is the descent
        out.arriveMaxMps = p.arriveMaxMps;
        out.valid = true;
        return true;
    }

    /**
     * The lob's readiness sub-reason ({@link FireReasons#SUB_RING_DEPTH}, then {@link FireReasons#SUB_LOB_BENCH}), or
     * {@link FireReasons#SUB_NONE} when both are done (G8).
     */
    public static int lobBlockSub(ShotParams p, boolean ringDepthMeasured) {
        if (!ringDepthMeasured) {
            return FireReasons.SUB_RING_DEPTH;
        }
        if (!p.lobBenchPassed) {
            return FireReasons.SUB_LOB_BENCH;
        }
        return FireReasons.SUB_NONE;
    }

    /** True for a piece the G410 path check applies to (NECTAR of either alliance, or an untyped ball). */
    public static boolean pathChecked(BallType piece) {
        return piece == null || piece == BallType.UNKNOWN || piece.isNectar();
    }

    /**
     * The G410 path check (7.5) over the arc's first {@code points} points ({@code x, y, z} floats): true when the
     * piece is checked, the FLOWERs are still locked, and some point that is descending (lower than the point before)
     * is below {@code flowerPathZM} and within {@code flowerPathRadiusM} horizontally of any FLOWER axis.
     */
    public static boolean pathConflict(float[] arcXyz, int points, BallType piece, boolean unlocked, ShotParams p) {
        if (unlocked || !pathChecked(piece)) {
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
