package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Robot geometry from the generated config (CONFIG-GEN.md 4): the turret frame, the Limelight lens, the shot heading,
 * the release center, and the wall-sensor rays. Pure static functions on primitives; results go into caller-owned
 * arrays, so nothing allocates (safe in the loop).
 *
 * <p>Frames. Robot frame R: floor, footprint center, +x forward (intake), +y left, +z up. Turret frame T: R turned by
 * the turret angle theta about the turret axis (QbConfig.Turret.AXIS) and raised by the lift height h:
 * {@code p_R = (AX, AY, h) + Rz(theta) p_T}. Theta 0 shoots toward -x (rear). Field frame F: see game.FieldFrames.
 * Meters and radians throughout.
 *
 * <p>The golden-pose test (GoldenPosesTest, check C8) holds these functions to the CAD's own points within 0.01 mm.
 */
public final class RobotGeometry {
    private RobotGeometry() {
    }

    /** Wall sensor indexes, in the order of QbConfig.WallSensors. */
    public static final int WALL_FRONT = 0;
    public static final int WALL_LEFT = 1;
    public static final int WALL_RIGHT = 2;
    public static final int WALL_REAR = 3;
    public static final int WALL_COUNT = 4;

    private static final double[] WALL_LENS_X = {QbConfig.WallSensors.FRONT_LENS_X_M,
            QbConfig.WallSensors.LEFT_LENS_X_M, QbConfig.WallSensors.RIGHT_LENS_X_M,
            QbConfig.WallSensors.REAR_LENS_X_M};
    private static final double[] WALL_LENS_Y = {QbConfig.WallSensors.FRONT_LENS_Y_M,
            QbConfig.WallSensors.LEFT_LENS_Y_M, QbConfig.WallSensors.RIGHT_LENS_Y_M,
            QbConfig.WallSensors.REAR_LENS_Y_M};
    private static final double[] WALL_LENS_Z = {QbConfig.WallSensors.FRONT_LENS_Z_M,
            QbConfig.WallSensors.LEFT_LENS_Z_M, QbConfig.WallSensors.RIGHT_LENS_Z_M,
            QbConfig.WallSensors.REAR_LENS_Z_M};
    private static final double[] WALL_DIR_X = {QbConfig.WallSensors.FRONT_DIR_X, QbConfig.WallSensors.LEFT_DIR_X,
            QbConfig.WallSensors.RIGHT_DIR_X, QbConfig.WallSensors.REAR_DIR_X};
    private static final double[] WALL_DIR_Y = {QbConfig.WallSensors.FRONT_DIR_Y, QbConfig.WallSensors.LEFT_DIR_Y,
            QbConfig.WallSensors.RIGHT_DIR_Y, QbConfig.WallSensors.REAR_DIR_Y};

    // ------------------------------------------------------------------------------------------- turret frame

    /**
     * A turret-frame point to the robot frame: {@code out = (AX, AY, h) + Rz(theta) (x, y, z)}.
     *
     * @param out length 3 or more; receives x, y, z in meters (robot frame)
     */
    public static void turretToRobot(double xT, double yT, double zT, double thetaRad, double liftM, double[] out) {
        double c = StrictMath.cos(thetaRad);
        double s = StrictMath.sin(thetaRad);
        out[0] = QbConfig.Turret.AXIS_X_M + c * xT - s * yT;
        out[1] = QbConfig.Turret.AXIS_Y_M + s * xT + c * yT;
        out[2] = zT + liftM;
    }

    /** The Limelight lens in the robot frame (the code constant: the user's 100 mm lateral offset, decision 8b). */
    public static void limelightLensRobot(double thetaRad, double liftM, double[] out) {
        turretToRobot(QbConfig.Limelight.LENS_X_M, QbConfig.Limelight.LENS_Y_M, QbConfig.Limelight.LENS_Z_M, thetaRad,
                liftM, out);
    }

    /** The shot heading in the robot frame, wrapped to (-pi, pi]: theta 0 shoots toward -x, so this is theta + pi. */
    public static double shotHeadingRobotRad(double thetaRad) {
        return wrapRad(Math.PI + thetaRad);
    }

    /** An angle wrapped to (-pi, pi]. */
    public static double wrapRad(double a) {
        double w = a % (2.0 * Math.PI);
        if (w <= -Math.PI) {
            w += 2.0 * Math.PI;
        } else if (w > Math.PI) {
            w -= 2.0 * Math.PI;
        }
        return w;
    }

    // ------------------------------------------------------------------------------------------- release

    /** The fractional ShotGeometry row of a hood angle, clamped to the table (hood stops). */
    private static double rowOf(double hoodRad) {
        double r = Math.toDegrees(hoodRad) - QbConfig.ShotGeometry.FIRST_HOOD_DEG;
        if (r < 0.0) {
            return 0.0;
        }
        double last = QbConfig.ShotGeometry.ROWS - 1;
        return r > last ? last : r;
    }

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }

    /** Launch elevation (alpha_geom) at a hood angle, radians: linear between the 1 deg table rows. */
    public static double releaseElevationRad(boolean nectar, double hoodRad) {
        double r = rowOf(hoodRad);
        int i = (int) Math.floor(r);
        int j = Math.min(i + 1, QbConfig.ShotGeometry.ROWS - 1);
        double t = r - i;
        return nectar ? lerp(QbConfig.ShotGeometry.nectarElevationRad(i), QbConfig.ShotGeometry.nectarElevationRad(j), t)
                : lerp(QbConfig.ShotGeometry.pollenElevationRad(i), QbConfig.ShotGeometry.pollenElevationRad(j), t);
    }

    /** Pinch gap at the ball's float, meters. */
    public static double releaseGapM(boolean nectar, double hoodRad) {
        double r = rowOf(hoodRad);
        int i = (int) Math.floor(r);
        int j = Math.min(i + 1, QbConfig.ShotGeometry.ROWS - 1);
        double t = r - i;
        return nectar ? lerp(QbConfig.ShotGeometry.nectarGapM(i), QbConfig.ShotGeometry.nectarGapM(j), t)
                : lerp(QbConfig.ShotGeometry.pollenGapM(i), QbConfig.ShotGeometry.pollenGapM(j), t);
    }

    /**
     * The release center in the turret frame at lift 0 (y is 0: the shooter plane holds the turret axis).
     *
     * @param out length 2 or more; receives x, z in meters
     */
    public static void releaseCenterTurret(boolean nectar, double hoodRad, double[] out) {
        double r = rowOf(hoodRad);
        int i = (int) Math.floor(r);
        int j = Math.min(i + 1, QbConfig.ShotGeometry.ROWS - 1);
        double t = r - i;
        if (nectar) {
            out[0] = lerp(QbConfig.ShotGeometry.nectarReleaseXM(i), QbConfig.ShotGeometry.nectarReleaseXM(j), t);
            out[1] = lerp(QbConfig.ShotGeometry.nectarReleaseZM(i), QbConfig.ShotGeometry.nectarReleaseZM(j), t);
        } else {
            out[0] = lerp(QbConfig.ShotGeometry.pollenReleaseXM(i), QbConfig.ShotGeometry.pollenReleaseXM(j), t);
            out[1] = lerp(QbConfig.ShotGeometry.pollenReleaseZM(i), QbConfig.ShotGeometry.pollenReleaseZM(j), t);
        }
    }

    /**
     * The release center in the robot frame at a turret angle and lift height.
     *
     * @param out length 3 or more; receives x, y, z in meters
     */
    public static void releaseCenterRobot(boolean nectar, double hoodRad, double thetaRad, double liftM, double[] out) {
        releaseCenterTurret(nectar, hoodRad, out);
        double x = out[0];
        double z = out[1];
        turretToRobot(x, 0.0, z, thetaRad, liftM, out);
    }

    // ------------------------------------------------------------------------------------------- wall sensors

    /**
     * A wall sensor's lens in the field frame for a robot pose (the tracking point is the robot origin).
     *
     * @param out length 2 or more; receives x, y in meters (frame F)
     */
    public static void wallLensField(int sensor, double xF, double yF, double psiRad, double[] out) {
        double c = StrictMath.cos(psiRad);
        double s = StrictMath.sin(psiRad);
        out[0] = xF + c * WALL_LENS_X[sensor] - s * WALL_LENS_Y[sensor];
        out[1] = yF + s * WALL_LENS_X[sensor] + c * WALL_LENS_Y[sensor];
    }

    /** A wall sensor's lens height above the tile top, meters. */
    public static double wallLensZ(int sensor) {
        return WALL_LENS_Z[sensor];
    }

    /**
     * The range a wall sensor should read in a square field of side {@code fieldSizeM} (walls at x = 0, x = L, y = 0,
     * y = L: the wall inside faces), or NaN when the beam meets the nearest wall more than {@code maxIncidenceRad}
     * from square (the reading is not trusted). The beam is horizontal; elements on the field are not modeled.
     */
    public static double wallRayRangeM(int sensor, double xF, double yF, double psiRad, double fieldSizeM,
                                       double maxIncidenceRad) {
        double c = StrictMath.cos(psiRad);
        double s = StrictMath.sin(psiRad);
        double lx = xF + c * WALL_LENS_X[sensor] - s * WALL_LENS_Y[sensor];
        double ly = yF + s * WALL_LENS_X[sensor] + c * WALL_LENS_Y[sensor];
        double dx = c * WALL_DIR_X[sensor] - s * WALL_DIR_Y[sensor];
        double dy = s * WALL_DIR_X[sensor] + c * WALL_DIR_Y[sensor];
        double best = Double.POSITIVE_INFINITY;
        double bestCos = 0.0;
        if (dx > 1e-12) {
            double r = (fieldSizeM - lx) / dx;
            if (r >= 0.0 && r < best) {
                best = r;
                bestCos = dx;
            }
        } else if (dx < -1e-12) {
            double r = -lx / dx;
            if (r >= 0.0 && r < best) {
                best = r;
                bestCos = -dx;
            }
        }
        if (dy > 1e-12) {
            double r = (fieldSizeM - ly) / dy;
            if (r >= 0.0 && r < best) {
                best = r;
                bestCos = dy;
            }
        } else if (dy < -1e-12) {
            double r = -ly / dy;
            if (r >= 0.0 && r < best) {
                best = r;
                bestCos = -dy;
            }
        }
        if (Double.isInfinite(best) || bestCos < StrictMath.cos(maxIncidenceRad)) {
            return Double.NaN;
        }
        return best;
    }
}
