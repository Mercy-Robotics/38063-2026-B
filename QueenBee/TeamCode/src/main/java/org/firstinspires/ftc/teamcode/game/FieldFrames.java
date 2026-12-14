package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Field frames (CONFIG-GEN.md 4.7). One field size everywhere: {@link #SIZE_M} from field.size (data/field.json: the
 * manual's nominal 144 in, 9.2, until the team measures its own field, docs/FIELD-MEASURE.md).
 *
 * <ul>
 * <li>F (Queen Bee): the red-alliance-wall and audience-wall corner at the walls' inside faces, on the tile top; +x
 * toward the blue alliance wall, +y away from the audience; heading counterclockwise from +x. Meters, radians.</li>
 * <li>Pedro and Kinetic ("pedro"): the same corner and axes in inches ({@code x_in = x_m / 0.0254}).</li>
 * <li>FTC SDK field frame (Kinetic "ftc", AprilTag and Limelight poses): field center origin, +x toward the audience,
 * +y from the red wall toward blue: {@code x_F = y_ftc + S/2, y_F = S/2 - x_ftc, psi_F = psi_ftc - 90 deg}.</li>
 * <li>Field-center frame (local checks only): origin at the field center, F's axes, millimeters.</li>
 * </ul>
 *
 * <p>The alliance flip is the half-turn about the field center: {@code (x, y, psi) -> (S - x, S - y, psi + pi)}
 * (Kinetic's "rotate180"). Pure static functions; results go into caller-owned arrays (no allocation).
 */
public final class FieldFrames {
    private FieldFrames() {
    }

    /** Field size, wall inside face to wall inside face, meters. */
    public static final double SIZE_M = FieldConfig.FIELD_SIZE_M;
    /** Half the field size, meters. */
    public static final double HALF_M = SIZE_M / 2.0;
    /** Meters per inch. */
    public static final double M_PER_IN = 0.0254;
    /** Field size in inches. */
    public static final double SIZE_IN = SIZE_M / M_PER_IN;
    /** The field-center frame's origin in F, millimeters along each axis. */
    public static final double CENTER_OFFSET_MM = SIZE_M * 1000.0 / 2.0;

    /** Meters (F) to inches (Pedro, Kinetic). */
    public static double toInches(double meters) {
        return meters / M_PER_IN;
    }

    /** Inches (Pedro, Kinetic) to meters (F). */
    public static double toMeters(double inches) {
        return inches * M_PER_IN;
    }

    /** A heading wrapped to (-pi, pi]. */
    public static double wrapRad(double a) {
        double w = a % (2.0 * Math.PI);
        if (w <= -Math.PI) {
            w += 2.0 * Math.PI;
        } else if (w > Math.PI) {
            w -= 2.0 * Math.PI;
        }
        return w;
    }

    /**
     * The alliance flip of a pose in F (meters): the half-turn about the field center.
     *
     * @param out length 3 or more; receives x, y (m) and the heading (rad, wrapped)
     */
    public static void flip(double x, double y, double psiRad, double[] out) {
        out[0] = SIZE_M - x;
        out[1] = SIZE_M - y;
        out[2] = wrapRad(psiRad + Math.PI);
    }

    /** The alliance flip in inches (Pedro): the same half-turn with S = {@link #SIZE_IN}. */
    public static void flipInches(double xIn, double yIn, double psiRad, double[] out) {
        out[0] = SIZE_IN - xIn;
        out[1] = SIZE_IN - yIn;
        out[2] = wrapRad(psiRad + Math.PI);
    }

    /**
     * An FTC SDK field-frame pose (center origin, meters) to F.
     *
     * @param out length 3 or more; receives x, y (m) and the heading (rad, wrapped)
     */
    public static void ftcToF(double xFtc, double yFtc, double psiFtcRad, double[] out) {
        out[0] = yFtc + HALF_M;
        out[1] = HALF_M - xFtc;
        out[2] = wrapRad(psiFtcRad - Math.PI / 2.0);
    }

    /** An F pose to the FTC SDK field frame (the inverse of {@link #ftcToF}). */
    public static void fToFtc(double x, double y, double psiRad, double[] out) {
        out[0] = HALF_M - y;
        out[1] = x - HALF_M;
        out[2] = wrapRad(psiRad + Math.PI / 2.0);
    }

    /** A field-center coordinate (millimeters from the field center) to F meters (local checks only). */
    public static double centerMmToFMeters(double centerMm) {
        return (centerMm + CENTER_OFFSET_MM) / 1000.0;
    }

    /**
     * A robot-frame point to F for a robot pose: {@code p_F = (x, y) + Rz(psi) p_R}.
     *
     * @param out length 2 or more; receives x, y in meters
     */
    public static void robotToField(double xF, double yF, double psiRad, double xR, double yR, double[] out) {
        double c = StrictMath.cos(psiRad);
        double s = StrictMath.sin(psiRad);
        out[0] = xF + c * xR - s * yR;
        out[1] = yF + s * xR + c * yR;
    }
}
