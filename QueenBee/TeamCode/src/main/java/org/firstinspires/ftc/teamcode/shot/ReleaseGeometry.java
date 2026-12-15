package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * Where the ball leaves the wheels (SHOT-PHYSICS.md 5.5). The release point per piece and hood angle comes from the
 * CAD's tables ({@code QbConfig.ShotGeometry}: hood 45 to 80 deg by 1 deg, turret frame at lift 0), read linearly
 * between rows; the lift adds its height; the turret turns it about its axis; the robot pose puts it in the field.
 * <p>
 * Turret frame: x along the turret's zero direction (robot x at turret 0), z up from the floor; the shot leaves toward
 * -x (rearward at turret 0), so {@code u = -x} is the distance along the shot. Robot frame B from the turret angle psi:
 * {@code x_B = axisX + x cos psi}, {@code y_B = axisY + x sin psi}, {@code z_B = z + lift}. Field: rotate by theta, add (x, y).
 * <p>
 * {@link #formula} is 5.5's line-of-centers formula, kept as the cross-check (about 2 mm from the CAD table; see
 * ReleaseGeometryTest) and as the fallback.
 */
public final class ReleaseGeometry {
    private static final double ROW_RAD = Math.PI / 180.0;
    private static final double FIRST_HOOD_RAD = QbConfig.ShotGeometry.hoodRad(0);
    private static final int ROWS = QbConfig.ShotGeometry.ROWS;

    /** Turret axis in the robot frame. */
    public static final double AXIS_X_M = QbConfig.Turret.AXIS_X_M;
    public static final double AXIS_Y_M = QbConfig.Turret.AXIS_Y_M;
    /** Main shaft in the turret frame (x, z) at lift 0. */
    public static final double SHAFT_X_M = QbConfig.Shooter.MAIN_SHAFT_X_M;
    public static final double SHAFT_Z_M = QbConfig.Shooter.MAIN_SHAFT_Z_M;

    private ReleaseGeometry() {
    }

    /** The fractional table row of a hood angle, clamped to the table (0 to ROWS - 1). */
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

    /** True when the hood angle is inside the table (45 to 80 deg). */
    public static boolean inTable(double hoodRad) {
        double r = (hoodRad - FIRST_HOOD_RAD) / ROW_RAD;
        return r >= -1e-9 && r <= ROWS - 1 + 1e-9;
    }

    private static double lerp(double a, double b, double f) {
        return a + (b - a) * f;
    }

    /** Release x in the turret frame (m, lift 0). */
    public static double releaseXM(int piece, double hoodRad) {
        double r = row(hoodRad);
        int i = (int) r;
        int j = i + 1 < ROWS ? i + 1 : i;
        double f = r - i;
        return piece == ShotParams.NECTAR
                ? lerp(QbConfig.ShotGeometry.nectarReleaseXM(i), QbConfig.ShotGeometry.nectarReleaseXM(j), f)
                : lerp(QbConfig.ShotGeometry.pollenReleaseXM(i), QbConfig.ShotGeometry.pollenReleaseXM(j), f);
    }

    /** Release z in the turret frame (m, lift 0, above the floor). */
    public static double releaseZM(int piece, double hoodRad) {
        double r = row(hoodRad);
        int i = (int) r;
        int j = i + 1 < ROWS ? i + 1 : i;
        double f = r - i;
        return piece == ShotParams.NECTAR
                ? lerp(QbConfig.ShotGeometry.nectarReleaseZM(i), QbConfig.ShotGeometry.nectarReleaseZM(j), f)
                : lerp(QbConfig.ShotGeometry.pollenReleaseZM(i), QbConfig.ShotGeometry.pollenReleaseZM(j), f);
    }

    /** The geometric launch elevation of the table (rad), before the fitted offset dAlpha. */
    public static double elevationRad(int piece, double hoodRad) {
        double r = row(hoodRad);
        int i = (int) r;
        int j = i + 1 < ROWS ? i + 1 : i;
        double f = r - i;
        return piece == ShotParams.NECTAR
                ? lerp(QbConfig.ShotGeometry.nectarElevationRad(i), QbConfig.ShotGeometry.nectarElevationRad(j), f)
                : lerp(QbConfig.ShotGeometry.pollenElevationRad(i), QbConfig.ShotGeometry.pollenElevationRad(j), f);
    }

    /**
     * The hood angle whose table elevation is {@code elevationRad} (the inverse of {@link #elevationRad}; the table is
     * monotone). Clamped to the table; NaN for a non-finite input.
     */
    public static double hoodForElevation(int piece, double elevationRad) {
        if (!Double.isFinite(elevationRad)) {
            return Double.NaN;
        }
        double lo = elevationRad(piece, FIRST_HOOD_RAD);
        if (elevationRad <= lo) {
            return FIRST_HOOD_RAD;
        }
        for (int i = 0; i < ROWS - 1; i++) {
            double a = piece == ShotParams.NECTAR ? QbConfig.ShotGeometry.nectarElevationRad(i)
                    : QbConfig.ShotGeometry.pollenElevationRad(i);
            double b = piece == ShotParams.NECTAR ? QbConfig.ShotGeometry.nectarElevationRad(i + 1)
                    : QbConfig.ShotGeometry.pollenElevationRad(i + 1);
            if (elevationRad <= b) {
                return FIRST_HOOD_RAD + (i + (elevationRad - a) / (b - a)) * ROW_RAD;
            }
        }
        return FIRST_HOOD_RAD + (ROWS - 1) * ROW_RAD;
    }

    /**
     * The release point relative to the turret axis point (axisX, 0, 0) in the robot frame: the lever the turret turns
     * (m). {@code out = (x cos psi, x sin psi, z + lift)}.
     */
    public static void leverFromTurretAxis(double turretRad, double hoodRad, double liftM, int piece, Vec3 out) {
        double x = releaseXM(piece, hoodRad);
        double z = releaseZM(piece, hoodRad) + liftM;
        double c = StrictMath.cos(turretRad);
        double s = StrictMath.sin(turretRad);
        out.set(x * c, x * s, z);
    }

    /** The release point in the robot frame B (m): the lever plus the turret axis (x and y, as the solver uses it). */
    public static void pointInRobot(double turretRad, double hoodRad, double liftM, int piece, Vec3 out) {
        leverFromTurretAxis(turretRad, hoodRad, liftM, piece, out);
        out.x += AXIS_X_M;
        out.y += AXIS_Y_M;
    }

    /** The release point in the field frame F for a robot pose (x, y, theta) (m). */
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

    /** The shot's heading in the field at turret angle psi: theta + pi + psi (rad, not wrapped). */
    public static double shotHeadingRad(double thetaRad, double turretRad) {
        return thetaRad + Math.PI + turretRad;
    }

    /**
     * 5.5's formula in the turret frame at lift 0, at launch angle {@code alphaRad}: {@code P = S0 + (r1 + r_b - c_p)
     * e_r(alpha)}, {@code e_r = (-sin alpha, cos alpha)} in (u, z), {@code u = -x}. Writes x to {@code out[0]} and z to
     * {@code out[1]}.
     */
    public static void formula(double alphaRad, double ballRadiusM, double compressionM, double[] out) {
        double r1 = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
        double l = r1 + ballRadiusM - compressionM;
        double u = -SHAFT_X_M - l * StrictMath.sin(alphaRad);
        double z = SHAFT_Z_M + l * StrictMath.cos(alphaRad);
        out[0] = -u;
        out[1] = z;
    }
}
