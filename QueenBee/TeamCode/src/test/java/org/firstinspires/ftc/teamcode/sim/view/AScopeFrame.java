package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * The fixed transform from the sim's field frame P (Pedro: the red-alliance-wall and audience-wall corner on the tile
 * top, +x toward blue, +y away from the audience, +z up, m) to AdvantageScope's frame A for 2026-27 FTC fields
 * (SIM-3D-DESIGN 3.1: the field center, the Center/Rotated axes, m and rad):
 * <pre>
 * X_A = c - y_P,   Y_A = x_P - c,   Z_A = z_P,   heading_A = heading_P + 90 deg,   R_A = Rz(+90 deg) R_P
 * </pre>
 * with c the field center's offset from the corner along each axis. By default c is half of {@code field.size}
 * (data/field.json, the manual's nominal FIELD), so every number here is a game-manual value.
 * <p>
 * {@code -Dqb.ascopeCenterM=<m>} overrides c for {@code ascopeConvert} only: a real-robot log's P origin is the real
 * wall faces, so a real field whose center is not at half of {@code field.size} needs its own c. The sim never takes
 * it: the sim world (the HIVE pivot at y = field.size / 2, the HIVEs' x) is built on {@code field.size}, so moving c
 * alone would move every sim object off center. Lining a sim run up with a local field asset waits for the local
 * field model ({@code -Dqb.fieldCad}, SIM-3D-DESIGN 5.3). [VERIFY the axis map on the install, 13]
 */
public final class AScopeFrame {
    /** The center's offset from the P corner (m). */
    public final double centerM;

    /** System property for a real field's center offset (m), read by {@code ascopeConvert} only. */
    public static final String CENTER_PROPERTY = "qb.ascopeCenterM";

    public AScopeFrame(double centerM) {
        this.centerM = centerM;
    }

    /** The manual-value frame: c = field.size / 2. */
    public static AScopeFrame manual() {
        return new AScopeFrame(FieldConfig.FIELD_SIZE_M / 2.0);
    }

    /** The manual frame unless {@link #CENTER_PROPERTY} is set (a local override, for real-robot logs only). */
    public static AScopeFrame fromSystem() {
        String v = System.getProperty(CENTER_PROPERTY, "").trim();
        return v.isEmpty() ? manual() : new AScopeFrame(Double.parseDouble(v));
    }

    /** True when this frame uses the manual center. */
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

    /**
     * {@code q_A = q_z(+90 deg) * q_P} for a P-axes rotation {@code q_P = (w, x, y, z)}, written into {@code out} (w, x,
     * y, z) at {@code off}. With {@code q_z(90) = (c, 0, 0, c)}, c = sqrt(1/2).
     */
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
