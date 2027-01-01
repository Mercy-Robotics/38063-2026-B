package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Field frames.
 * <ul>
 * <li>F: the red-alliance-wall and audience-wall corner, on the tile top; +x toward the blue wall, +y away from the
 * audience, heading counterclockwise from +x; meters, radians. Pedro and Kinetic use the same frame in inches.</li>
 * <li>FTC SDK (AprilTag and Limelight poses): origin at the field center, +x toward the audience, +y from the red wall
 * toward the blue one.</li>
 * </ul> The alliance flip is a half turn about the field center.
 */
public final class FieldFrames {
    private FieldFrames() {
    }

    /** The side of frame F, a square centered on the field; the walls stand inside it. */
    public static final double SIZE_M = FieldConfig.FIELD_SIZE_M;
    /** The walls' inside faces, the same along x and y. */
    public static final double WALL_LOW_M = FieldConfig.FIELD_RAIL_INSET_M;
    public static final double WALL_HIGH_M = SIZE_M - WALL_LOW_M;
    public static final double HALF_M = SIZE_M / 2.0;
    public static final double M_PER_IN = 0.0254;
    public static final double SIZE_IN = SIZE_M / M_PER_IN;

    public static double toInches(double meters) {
        return meters / M_PER_IN;
    }

    public static double toMeters(double inches) {
        return inches * M_PER_IN;
    }

    /** Wrapped to (-pi, pi]. */
    public static double wrapRad(double a) {
        double w = a % (2.0 * Math.PI);
        if (w <= -Math.PI) {
            w += 2.0 * Math.PI;
        } else if (w > Math.PI) {
            w -= 2.0 * Math.PI;
        }
        return w;
    }

    /** The alliance flip. {@code out} receives x, y, and the wrapped heading. */
    public static void flip(double x, double y, double psiRad, double[] out) {
        out[0] = SIZE_M - x;
        out[1] = SIZE_M - y;
        out[2] = wrapRad(psiRad + Math.PI);
    }

    /** Center origin, meters, to F. {@code out} receives x, y, and the wrapped heading. */
    public static void ftcToF(double xFtc, double yFtc, double psiFtcRad, double[] out) {
        out[0] = yFtc + HALF_M;
        out[1] = HALF_M - xFtc;
        out[2] = wrapRad(psiFtcRad - Math.PI / 2.0);
    }

    /** The inverse of {@link #ftcToF}. */
    public static void fToFtc(double x, double y, double psiRad, double[] out) {
        out[0] = HALF_M - y;
        out[1] = x - HALF_M;
        out[2] = wrapRad(psiRad + Math.PI / 2.0);
    }

    /** A robot-frame point to F. */
    public static void robotToField(double xF, double yF, double psiRad, double xR, double yR, double[] out) {
        double c = StrictMath.cos(psiRad);
        double s = StrictMath.sin(psiRad);
        out[0] = xF + c * xR - s * yR;
        out[1] = yF + s * xR + c * yR;
    }
}
