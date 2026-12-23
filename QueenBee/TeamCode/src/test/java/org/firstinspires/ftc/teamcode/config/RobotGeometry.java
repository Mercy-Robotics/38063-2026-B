package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Robot geometry that the tests check against the CAD's golden points. Robot frame: floor, footprint center, +x
 * forward, +y left, +z up. Turret frame: turned by theta about the turret axis and raised by the lift height; theta 0
 * shoots toward -x. Meters and radians.
 */
public final class RobotGeometry {
    private RobotGeometry() {
    }

    public static final int WALL_FRONT = 0;
    public static final int WALL_LEFT = 1;
    public static final int WALL_RIGHT = 2;
    public static final int WALL_REAR = 3;
    private static final double[] WALL_LENS_X = {QbConfig.WallSensors.FRONT_LENS_X_M,
            QbConfig.WallSensors.LEFT_LENS_X_M, QbConfig.WallSensors.RIGHT_LENS_X_M,
            QbConfig.WallSensors.REAR_LENS_X_M};
    private static final double[] WALL_LENS_Y = {QbConfig.WallSensors.FRONT_LENS_Y_M,
            QbConfig.WallSensors.LEFT_LENS_Y_M, QbConfig.WallSensors.RIGHT_LENS_Y_M,
            QbConfig.WallSensors.REAR_LENS_Y_M};
    private static final double[] WALL_DIR_X = {QbConfig.WallSensors.FRONT_DIR_X, QbConfig.WallSensors.LEFT_DIR_X,
            QbConfig.WallSensors.RIGHT_DIR_X, QbConfig.WallSensors.REAR_DIR_X};
    private static final double[] WALL_DIR_Y = {QbConfig.WallSensors.FRONT_DIR_Y, QbConfig.WallSensors.LEFT_DIR_Y,
            QbConfig.WallSensors.RIGHT_DIR_Y, QbConfig.WallSensors.REAR_DIR_Y};

    /** @param out x, y, z in the robot frame */
    public static void turretToRobot(double xT, double yT, double zT, double thetaRad, double liftM, double[] out) {
        double c = StrictMath.cos(thetaRad);
        double s = StrictMath.sin(thetaRad);
        out[0] = QbConfig.Turret.AXIS_X_M + c * xT - s * yT;
        out[1] = QbConfig.Turret.AXIS_Y_M + s * xT + c * yT;
        out[2] = zT + liftM;
    }

    public static void limelightLensRobot(double thetaRad, double liftM, double[] out) {
        turretToRobot(QbConfig.Limelight.LENS_X_M, QbConfig.Limelight.LENS_Y_M, QbConfig.Limelight.LENS_Z_M, thetaRad,
                liftM, out);
    }

    public static double shotHeadingRobotRad(double thetaRad) {
        return wrapRad(Math.PI + thetaRad);
    }

    public static double wrapRad(double a) {
        double w = a % (2.0 * Math.PI);
        if (w <= -Math.PI) {
            w += 2.0 * Math.PI;
        } else if (w > Math.PI) {
            w -= 2.0 * Math.PI;
        }
        return w;
    }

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

    /**
     * The release center in the turret frame at lift 0.
     * @param out x, z (y is 0)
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

    /** @param out x, y, z in the robot frame */
    public static void releaseCenterRobot(boolean nectar, double hoodRad, double thetaRad, double liftM, double[] out) {
        releaseCenterTurret(nectar, hoodRad, out);
        double x = out[0];
        double z = out[1];
        turretToRobot(x, 0.0, z, thetaRad, liftM, out);
    }

    /**
     * A wall sensor's lens in the field frame.
     * @param out x, y
     */
    public static void wallLensField(int sensor, double xF, double yF, double psiRad, double[] out) {
        double c = StrictMath.cos(psiRad);
        double s = StrictMath.sin(psiRad);
        out[0] = xF + c * WALL_LENS_X[sensor] - s * WALL_LENS_Y[sensor];
        out[1] = yF + s * WALL_LENS_X[sensor] + c * WALL_LENS_Y[sensor];
    }

    /**
     * The range to the wall of a square field, or NaN when the beam is more than {@code maxIncidenceRad} from square.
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
