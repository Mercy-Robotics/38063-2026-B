package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The four wall sensors (TEST-PLAN.md 6.3 wall-ray row; LOCALIZATION.md 9.1; M3-PLAN.md 6). Each lens
 * ({@code QbConfig.WallSensors}) casts a 25 deg cone of 9 columns by 3 rows of rays (elevation -, 0, + half cone).
 * A ray returns from the nearest of:
 * <ul>
 * <li>the clear wall panel (inner faces at 0 and {@code FIELD_SIZE_M}), only below {@code FIELD_WALL_TOP_M}: a ray that
 * passes over the wall top returns nothing from the perimeter;</li>
 * <li>the opaque top rail band ({@link #RAIL_BAND_M} below the wall top), {@code FIELD_RAIL_INSET_M} nearer, once the
 * cone's upper edge reaches it ({@link #railFrom}, the M1 rule);</li>
 * <li>a {@link FieldBlockers} element (balls, robots, HIVE legs, FLOWERs), when blockers are set.</li>
 * </ul>
 * The floor returns nothing [est]. With no blockers, the middle row gives exactly the M1 planar reading (the upper
 * and lower rows are slant and never nearer on the perimeter), so every M1 and M2 run reads the same bits.
 *
 * <p>Clear-panel read-through ({@link #readThrough}): for a scripted window a face reads through the clear panel (the
 * beam passes and returns from beyond the wall), reporting the panel range plus a far distance. Per sensor bias
 * N(0, 5 mm), noise 3 mm + 1% of range, 0.5% dropouts, a new value every 20 ms (goBILDA analog) or 33 ms (front REV
 * 2m) [est, VERIFY in FL-08].
 *
 * <p>Truth labels per face (never robot inputs): the clean perimeter range ({@link #wallRangeM}), whether the latest
 * sample came from a blocker ({@link #blockedKind}) or through the panel ({@link #readThroughNow}). {@code LocTruth}
 * reads them to count accepted bad wall updates.
 */
final class WallRays {
    /** Faces in {@code WallSensorIO} order. */
    static final int FRONT = 0;
    static final int LEFT = 1;
    static final int RIGHT = 2;
    static final int REAR = 3;
    static final int RAYS = 9;
    static final int ROWS = 3;
    /**
     * Height of the top rail band below {@code FIELD_WALL_TOP_M}: a 1 in placeholder [est]. The manual gives no rail
     * size, so FL-04 measures the band on the team's own field with {@code field.wallTop} [MEASURE].
     */
    static final double RAIL_BAND_M = 0.0254;
    static final double ANALOG_PERIOD_S = 0.020;
    static final double REV_PERIOD_S = 0.033;
    static final double REV_MAX_MM = 2000.0;
    static final double REV_OUT_OF_RANGE_MM = 8190.0;   // [est] what the SDK returns past range

    private final double[] lensX = new double[4];
    private final double[] lensY = new double[4];
    private final double[] lensZ = new double[4];
    private final double[] dirRad = new double[4];
    private final double[] railFromM = new double[4];
    private final double[] biasM = new double[4];
    private final double[] sinceS = new double[4];
    private final double[] rowSin = new double[ROWS];
    private final double[] rowCos = new double[ROWS];
    private final SimNoise noise;
    private final boolean spread;

    /** Blockers in the cones (null: the perimeter only, the M1 form). */
    FieldBlockers blockers;
    private final double[] readThroughFromS = {-1, -1, -1, -1};
    private final double[] readThroughToS = {-1, -1, -1, -1};
    private final double[] readThroughBeyondM = new double[4];
    private double clockS;

    /** Latest true nearest range per face (m). */
    final double[] trueRangeM = new double[4];
    /** Latest reported range per face (m), held between sensor updates; NaN for a dropout. */
    final double[] reportedM = new double[4];
    /** Sensor sample count per face (a new value each period). */
    final long[] samples = new long[4];
    /** Truth: the latest sample's clean perimeter range (no blockers, no read-through), m. */
    final double[] wallRangeM = new double[4];
    /** Truth: what the latest sample hit when a blocker was nearer than the perimeter ({@code NONE} otherwise). */
    final FieldBlockers.Kind[] blockedKind = {FieldBlockers.Kind.NONE, FieldBlockers.Kind.NONE,
            FieldBlockers.Kind.NONE, FieldBlockers.Kind.NONE};
    /** Truth: the latest sample read through the clear panel. */
    final boolean[] readThroughNow = new boolean[4];

    WallRays(SimNoise noise, boolean spread) {
        this.noise = noise;
        this.spread = spread;
        set(FRONT, QbConfig.WallSensors.FRONT_LENS_X_M, QbConfig.WallSensors.FRONT_LENS_Y_M,
                QbConfig.WallSensors.FRONT_DIR_X, QbConfig.WallSensors.FRONT_DIR_Y, QbConfig.WallSensors.FRONT_LENS_Z_M);
        set(LEFT, QbConfig.WallSensors.LEFT_LENS_X_M, QbConfig.WallSensors.LEFT_LENS_Y_M,
                QbConfig.WallSensors.LEFT_DIR_X, QbConfig.WallSensors.LEFT_DIR_Y, QbConfig.WallSensors.LEFT_LENS_Z_M);
        set(RIGHT, QbConfig.WallSensors.RIGHT_LENS_X_M, QbConfig.WallSensors.RIGHT_LENS_Y_M,
                QbConfig.WallSensors.RIGHT_DIR_X, QbConfig.WallSensors.RIGHT_DIR_Y, QbConfig.WallSensors.RIGHT_LENS_Z_M);
        set(REAR, QbConfig.WallSensors.REAR_LENS_X_M, QbConfig.WallSensors.REAR_LENS_Y_M,
                QbConfig.WallSensors.REAR_DIR_X, QbConfig.WallSensors.REAR_DIR_Y, QbConfig.WallSensors.REAR_LENS_Z_M);
        for (int i = 0; i < 4; i++) {
            biasM[i] = spread ? noise.gaussian(0.005) : 0.0;
            sinceS[i] = 1e9;                          // first step takes a sample
        }
        double half = QbConfig.WallSensors.CONE_FULL_RAD / 2.0;
        for (int r = 0; r < ROWS; r++) {
            double e = -half + 2.0 * half * r / (ROWS - 1);
            rowSin[r] = r == 1 ? 0.0 : StrictMath.sin(e);
            rowCos[r] = r == 1 ? 1.0 : StrictMath.cos(e);
        }
    }

    private void set(int face, double x, double y, double dx, double dy, double z) {
        lensX[face] = x;
        lensY[face] = y;
        lensZ[face] = z;
        dirRad[face] = StrictMath.atan2(dy, dx);
        railFromM[face] = railFrom(z);
    }

    /**
     * Range (m) from which a lens at height {@code z} sees the top rail: where its cone's upper edge reaches the rail
     * band's bottom, (wall top - band - z) / tan(half cone) (TEST-PLAN.md 6.3), 0 for a lens at or above it. Only
     * {@code field.wallTop} [MEASURE], the band placeholder, and the robot's lens height and cone set it.
     */
    static double railFrom(double z) {
        double below = FieldConfig.FIELD_WALL_TOP_M - RAIL_BAND_M - z;
        return below <= 0.0 ? 0.0 : below / StrictMath.tan(QbConfig.WallSensors.CONE_FULL_RAD / 2.0);
    }

    /**
     * A scripted clear-panel read-through on {@code face} from {@code fromS} to {@code toS} (sim seconds): panel
     * returns report {@code beyondM} farther than the panel.
     */
    void readThrough(int face, double fromS, double toS, double beyondM) {
        readThroughFromS[face] = fromS;
        readThroughToS[face] = toS;
        readThroughBeyondM[face] = beyondM;
    }

    void step(SimChassis c, double h) {
        clockS += h;
        for (int face = 0; face < 4; face++) {
            sinceS[face] += h;
            double period = face == FRONT ? REV_PERIOD_S : ANALOG_PERIOD_S;
            if (sinceS[face] + 1e-12 < period) {
                continue;
            }
            sinceS[face] = 0.0;
            trueRangeM[face] = nearest(c, face);
            samples[face]++;
            if (spread && noise.chance(0.005)) {
                reportedM[face] = Double.NaN;
            } else {
                double r = trueRangeM[face];
                reportedM[face] = r + biasM[face] + (spread ? noise.gaussian(0.003 + 0.01 * r) : 0.0);
            }
        }
    }

    /** The nearest return across the cone, meters from the lens; fills the face's truth labels. */
    double nearest(SimChassis c, int face) {
        double cos = StrictMath.cos(c.headingRad);
        double sin = StrictMath.sin(c.headingRad);
        double ox = c.xM + cos * lensX[face] - sin * lensY[face];
        double oy = c.yM + sin * lensX[face] + cos * lensY[face];
        double oz = lensZ[face];
        double half = QbConfig.WallSensors.CONE_FULL_RAD / 2.0;
        boolean through = clockS >= readThroughFromS[face] && clockS < readThroughToS[face];
        double best = Double.POSITIVE_INFINITY;
        double bestWall = Double.POSITIVE_INFINITY;
        FieldBlockers.Kind kind = FieldBlockers.Kind.NONE;
        boolean bestThrough = false;
        for (int k = 0; k < RAYS; k++) {
            double a = c.headingRad + dirRad[face] - half + 2.0 * half * k / (RAYS - 1);
            double dx = StrictMath.cos(a);
            double dy = StrictMath.sin(a);
            // Horizontal distances to the panel and the rail plane along this column (the M1 numbers).
            double panel = hit(ox, oy, dx, dy, 0.0);
            double rail = hit(ox, oy, dx, dy, FieldConfig.FIELD_RAIL_INSET_M);
            for (int r = 0; r < ROWS; r++) {
                double wall = Double.POSITIVE_INFINITY;
                boolean viaPanel = false;
                if (r == 1) {
                    // The middle row: exactly the M1 planar rule.
                    wall = panel;
                    viaPanel = true;
                    if (rail >= railFromM[face] && rail < wall) {
                        wall = rail;
                        viaPanel = false;
                    }
                } else {
                    double zPanel = oz + panel * rowSin[r] / rowCos[r];
                    if (zPanel <= FieldConfig.FIELD_WALL_TOP_M && zPanel >= 0.0) {
                        wall = panel / rowCos[r];
                        viaPanel = true;
                    }
                    double zRail = oz + rail * rowSin[r] / rowCos[r];
                    if (zRail <= FieldConfig.FIELD_WALL_TOP_M && zRail >= FieldConfig.FIELD_WALL_TOP_M - RAIL_BAND_M
                            && rail / rowCos[r] < wall) {
                        wall = rail / rowCos[r];
                        viaPanel = false;
                    }
                }
                bestWall = Math.min(bestWall, wall);
                double d = wall;
                boolean dThrough = false;
                if (through && viaPanel) {
                    d = wall + readThroughBeyondM[face];
                    dThrough = true;
                }
                FieldBlockers.Kind dKind = FieldBlockers.Kind.NONE;
                if (blockers != null) {
                    double b = blockers.hit(ox, oy, oz, dx * rowCos[r], dy * rowCos[r], rowSin[r], d);
                    if (b < d) {
                        d = b;
                        dKind = blockers.lastKind;
                        dThrough = false;
                    }
                }
                if (d < best) {
                    best = d;
                    kind = dKind;
                    bestThrough = dThrough;
                }
            }
        }
        wallRangeM[face] = bestWall;
        blockedKind[face] = kind;
        readThroughNow[face] = bestThrough;
        return best;
    }

    /** Distance along (dx, dy) from (ox, oy) to the box inset by {@code inset} from the wall panel's inner faces. */
    private static double hit(double ox, double oy, double dx, double dy, double inset) {
        double lo = inset;
        double hi = FieldConfig.FIELD_SIZE_M - inset;
        double t = Double.POSITIVE_INFINITY;
        if (dx > 1e-12) {
            t = Math.min(t, (hi - ox) / dx);
        } else if (dx < -1e-12) {
            t = Math.min(t, (lo - ox) / dx);
        }
        if (dy > 1e-12) {
            t = Math.min(t, (hi - oy) / dy);
        } else if (dy < -1e-12) {
            t = Math.min(t, (lo - oy) / dy);
        }
        return Math.max(0.0, t);
    }
}
