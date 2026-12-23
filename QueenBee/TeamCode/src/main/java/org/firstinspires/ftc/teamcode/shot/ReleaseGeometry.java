package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * Where the ball leaves the wheels, from the CAD tables in {@code QbConfig.ShotGeometry} (one row per degree of hood).
 * Turret frame: x along the turret's zero direction, z up from the floor. The shot leaves toward -x, rearward at turret
 * 0.
 */
public final class ReleaseGeometry {
    private static final double ROW_RAD = Math.PI / 180.0;
    private static final double FIRST_HOOD_RAD = QbConfig.ShotGeometry.hoodRad(0);
    private static final int ROWS = QbConfig.ShotGeometry.ROWS;

    public static final double AXIS_X_M = QbConfig.Turret.AXIS_X_M;
    public static final double AXIS_Y_M = QbConfig.Turret.AXIS_Y_M;

    // [piece][row]
    private static final double[][] RELEASE_X_M = new double[2][ROWS];
    private static final double[][] RELEASE_Z_M = new double[2][ROWS];
    private static final double[][] ELEVATION_RAD = new double[2][ROWS];

    static {
        for (int i = 0; i < ROWS; i++) {
            RELEASE_X_M[0][i] = QbConfig.ShotGeometry.pollenReleaseXM(i);
            RELEASE_X_M[1][i] = QbConfig.ShotGeometry.nectarReleaseXM(i);
            RELEASE_Z_M[0][i] = QbConfig.ShotGeometry.pollenReleaseZM(i);
            RELEASE_Z_M[1][i] = QbConfig.ShotGeometry.nectarReleaseZM(i);
            ELEVATION_RAD[0][i] = QbConfig.ShotGeometry.pollenElevationRad(i);
            ELEVATION_RAD[1][i] = QbConfig.ShotGeometry.nectarElevationRad(i);
        }
    }

    private ReleaseGeometry() {
    }

    /** The fractional table row, clamped to the table. */
    public static double row(double hoodRad) {
        double r = (hoodRad - FIRST_HOOD_RAD) / ROW_RAD;
        if (r < 0.0) {
            return 0.0;
        }
        if (r > ROWS - 1) {
            return ROWS - 1;
        }
        return r;
    }

    private static double read(double[][] table, int piece, double hoodRad) {
        double[] t = table[piece == ShotParams.NECTAR ? 1 : 0];
        double r = row(hoodRad);
        int i = (int) r;
        int j = i + 1 < ROWS ? i + 1 : i;
        return t[i] + (t[j] - t[i]) * (r - i);
    }

    /** Turret frame (m). */
    public static double releaseXM(int piece, double hoodRad) {
        return read(RELEASE_X_M, piece, hoodRad);
    }

    /** Above the floor at lift 0 (m). */
    public static double releaseZM(int piece, double hoodRad) {
        return read(RELEASE_Z_M, piece, hoodRad);
    }

    /** The table's launch elevation, before the fitted offset. */
    public static double elevationRad(int piece, double hoodRad) {
        return read(ELEVATION_RAD, piece, hoodRad);
    }

    /** The inverse of {@link #elevationRad}, clamped to the table. NaN for a non-finite input. */
    public static double hoodForElevation(int piece, double elevationRad) {
        if (!Double.isFinite(elevationRad)) {
            return Double.NaN;
        }
        double[] t = ELEVATION_RAD[piece == ShotParams.NECTAR ? 1 : 0];
        if (elevationRad <= t[0]) {
            return FIRST_HOOD_RAD;
        }
        for (int i = 0; i < ROWS - 1; i++) {
            if (elevationRad <= t[i + 1]) {
                return FIRST_HOOD_RAD + (i + (elevationRad - t[i]) / (t[i + 1] - t[i])) * ROW_RAD;
            }
        }
        return FIRST_HOOD_RAD + (ROWS - 1) * ROW_RAD;
    }

    /** The release point from the turret axis, robot-frame directions (m); z is above the floor. */
    public static void leverFromTurretAxis(double turretRad, double hoodRad, double liftM, int piece, Vec3 out) {
        double x = releaseXM(piece, hoodRad);
        double z = releaseZM(piece, hoodRad) + liftM;
        double c = StrictMath.cos(turretRad);
        double s = StrictMath.sin(turretRad);
        out.set(x * c, x * s, z);
    }

    /** Robot frame (m). */
    public static void pointInRobot(double turretRad, double hoodRad, double liftM, int piece, Vec3 out) {
        leverFromTurretAxis(turretRad, hoodRad, liftM, piece, out);
        out.x += AXIS_X_M;
        out.y += AXIS_Y_M;
    }

    /** Field frame (m). */
    public static void pointInField(double xM, double yM, double thetaRad, double turretRad, double hoodRad,
                                    double liftM, int piece, Vec3 out) {
        pointInRobot(turretRad, hoodRad, liftM, piece, out);
        double c = StrictMath.cos(thetaRad);
        double s = StrictMath.sin(thetaRad);
        double bx = out.x;
        double by = out.y;
        out.x = xM + c * bx - s * by;
        out.y = yM + s * bx + c * by;
    }

    /** theta + pi + psi, not wrapped. */
    public static double shotHeadingRad(double thetaRad, double turretRad) {
        return thetaRad + Math.PI + turretRad;
    }
}
