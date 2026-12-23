package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * The sim's and robot's field frame P (Pedro: the corner of the red alliance wall and the audience wall on the tile top, +x
 * toward blue, +y away from the audience, +z up) to AdvantageScope's field-center frame A, m and rad:
 * <pre>
 * X_A = c - y_P,   Y_A = x_P - c,   Z_A = z_P,   heading_A = heading_P + 90 deg
 * </pre>
 * with c the field center's offset from the corner. [VERIFY the axis map on the install]
 */
public final class AScopeFrame {
    /** c (m). */
    public final double centerM;

    public AScopeFrame(double centerM) {
        this.centerM = centerM;
    }

    /** The manual's nominal FIELD: c = field.size / 2. */
    public static AScopeFrame manual() {
        return new AScopeFrame(FieldConfig.FIELD_SIZE_M / 2.0);
    }

    public boolean isManual() {
        return centerM == FieldConfig.FIELD_SIZE_M / 2.0;
    }

    public double x(double xP, double yP) {
        return centerM - yP;
    }

    public double y(double xP, double yP) {
        return xP - centerM;
    }

    /** heading_A = heading_P + 90 deg, wrapped to (-pi, pi]. */
    public static double heading(double headingP) {
        return wrap(headingP + 0.5 * StrictMath.PI);
    }

    /** {@code q_A = q_z(+90 deg) * q_P} for {@code q_P = (w, x, y, z)}, written into {@code out} (w, x, y, z) at {@code off}. */
    public static void rotation(double w, double x, double y, double z, double[] out, int off) {
        double c = StrictMath.sqrt(0.5);
        out[off] = c * (w - z);
        out[off + 1] = c * (x - y);
        out[off + 2] = c * (y + x);
        out[off + 3] = c * (z + w);
    }

    static double wrap(double a) {
        double r = a % (2.0 * StrictMath.PI);
        if (r > StrictMath.PI) {
            r -= 2.0 * StrictMath.PI;
        } else if (r <= -StrictMath.PI) {
            r += 2.0 * StrictMath.PI;
        }
        return r;
    }
}
