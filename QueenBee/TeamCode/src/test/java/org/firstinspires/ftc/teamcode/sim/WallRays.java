package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The four wall sensors against the perimeter only (TEST-PLAN.md 6.3 wall-ray row, M1 form: no HIVE, FLOWER, robot,
 * or ball targets yet). Each lens ({@code QbConfig.WallSensors}) casts 9 rays across its 25 deg cone in the plane;
 * the nearest hit on the wall panel (inner faces at 0 and {@code FIELD_SIZE_M}) or, once the cone's upper edge reaches
 * the top rail band ({@link #railFrom}), the rail face {@code FIELD_RAIL_INSET_M} nearer. Per sensor bias N(0, 5 mm),
 * noise 3 mm + 1% of range, 0.5% dropouts, and a new value every 20 ms (goBILDA analog) or 33 ms (front REV 2m) [est,
 * VERIFY in FL-08].
 */
final class WallRays {
    /** Faces in {@code WallSensorIO} order. */
    static final int FRONT = 0;
    static final int LEFT = 1;
    static final int RIGHT = 2;
    static final int REAR = 3;
    static final int RAYS = 9;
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
    private final double[] dirRad = new double[4];
    private final double[] railFromM = new double[4];
    private final double[] biasM = new double[4];
    private final double[] sinceS = new double[4];
    private final SimNoise noise;
    private final boolean spread;

    /** Latest true nearest range per face (m). */
    final double[] trueRangeM = new double[4];
    /** Latest reported range per face (m), held between sensor updates; NaN for a dropout. */
    final double[] reportedM = new double[4];
    /** Sensor sample count per face (a new value each period). */
    final long[] samples = new long[4];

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
    }

    private void set(int face, double x, double y, double dx, double dy, double z) {
        lensX[face] = x;
        lensY[face] = y;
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

    void step(SimChassis c, double h) {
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

    /** The nearest perimeter hit across the cone, meters from the lens. */
    double nearest(SimChassis c, int face) {
        double cos = StrictMath.cos(c.headingRad);
        double sin = StrictMath.sin(c.headingRad);
        double ox = c.xM + cos * lensX[face] - sin * lensY[face];
        double oy = c.yM + sin * lensX[face] + cos * lensY[face];
        double half = QbConfig.WallSensors.CONE_FULL_RAD / 2.0;
        double best = Double.POSITIVE_INFINITY;
        for (int k = 0; k < RAYS; k++) {
            double a = c.headingRad + dirRad[face] - half + 2.0 * half * k / (RAYS - 1);
            double dx = StrictMath.cos(a);
            double dy = StrictMath.sin(a);
            double d = hit(ox, oy, dx, dy, 0.0);
            double rail = hit(ox, oy, dx, dy, FieldConfig.FIELD_RAIL_INSET_M);
            if (rail >= railFromM[face]) {
                d = Math.min(d, rail);
            }
            best = Math.min(best, d);
        }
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
