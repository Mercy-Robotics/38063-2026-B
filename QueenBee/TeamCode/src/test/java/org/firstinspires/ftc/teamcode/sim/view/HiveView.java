package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;

/**
 * Where the view draws each HIVE (SIM-3D-DESIGN 3.4, 5.3): a model whose origin is on the pivot axis, turned about the
 * axis by the tip state. The pivot is the manual's (Competition Manual TU13 9.6: the axis 43.95 in above the TILES,
 * along x at the FIELD's middle in y; x at each HIVE's center, {@code FieldConfig}). The tilt about +x_P is
 * {@code phi = -s * halfSwing}: s = +1 lifts the audience-side CELL. In frame A the HIVE's pose is the pivot and the
 * rotation {@code Rz(+90 deg) Rx(phi)}, which is WPILib's {@code new Rotation3d(phi, 0, PI / 2)}; a HIVE model authored
 * in the P axes and loaded with no extra rotation then sits right.
 * <p>
 * The Kinetic viewer contract (G47, {@link AScopeContract}) carries only the angle: {@link #angle} is phi, the
 * right-hand rotation about the axis from the red HIVE's pivot toward the blue one's (+x_P), 0 level, negative with the
 * audience-side CELL up.
 * <p>
 * The half swing is the sim's own ({@link Hives#HALF_SWING_RAD}: {@code hive.halfSwing} in data/field.json, 30 deg
 * [MEASURE]) unless a local field asset needs its own: {@code -Dqb.hiveHalfSwingDeg=<deg>} (local runs only;
 * {@code Sim/Meta} then names the field model as not {@code manual}).
 */
public final class HiveView {
    /** System property for a local field asset's half swing (deg). */
    public static final String HALF_SWING_PROPERTY = "qb.hiveHalfSwingDeg";

    public final AScopeFrame frame;
    /** Half swing the view draws (rad). */
    public final double halfSwingRad;
    private final double[] p = new double[3];

    public HiveView(AScopeFrame frame, double halfSwingRad) {
        this.frame = frame;
        this.halfSwingRad = halfSwingRad;
    }

    /** The manual frame and the sim's half swing. */
    public static HiveView manual() {
        return new HiveView(AScopeFrame.manual(), Hives.HALF_SWING_RAD);
    }

    /** {@code frame}, and the sim's half swing unless {@link #HALF_SWING_PROPERTY} is set. */
    public static HiveView fromSystem(AScopeFrame frame) {
        String v = System.getProperty(HALF_SWING_PROPERTY, "").trim();
        return new HiveView(frame, v.isEmpty() ? Hives.HALF_SWING_RAD : StrictMath.toRadians(Double.parseDouble(v)));
    }

    /** True when the half swing is the sim's own. */
    public boolean isManual() {
        return halfSwingRad == Hives.HALF_SWING_RAD && frame.isManual();
    }

    /** The pivot of {@code hive} in frame P (m): x, y, z into {@code out}. */
    public static void pivotP(int hive, double[] out) {
        out[0] = hive == Hives.RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        out[1] = FieldConfig.FIELD_SIZE_M / 2.0;
        out[2] = FieldConfig.HIVE_PIVOT_Z_M;
    }

    /** The tilt about +x_P for tip state {@code s} (rad). */
    public double phi(double s) {
        return -s * halfSwingRad;
    }

    /**
     * The HIVE angle of the viewer contract ({@code AScope/Field/Elements/hive*}, rad) for tip state {@code s}: phi.
     * With the 30 deg half swing, AUD UP (s = +1) is -0.5236 and REAR UP (s = -1) is +0.5236.
     */
    public double angle(double s) {
        return phi(s) + 0.0; // level is +0.0, not -0.0
    }

    /**
     * The HIVE's pose in frame A for tip state {@code s}: x, y, z (m), then the quaternion w, x, y, z, into
     * {@code out[0..6]}.
     */
    public void poseA(int hive, double s, double[] out) {
        pivotP(hive, p);
        out[0] = frame.x(p[0], p[1]);
        out[1] = frame.y(p[0], p[1]);
        out[2] = p[2];
        double h = 0.5 * phi(s);
        AScopeFrame.rotation(StrictMath.cos(h), StrictMath.sin(h), 0.0, 0.0, out, 3);
    }

    /**
     * A point fixed to the HIVE: {@code bodyP} is its place (frame P, m) with the HIVE at tip state {@code sRef}; the
     * result is its place at tip state {@code s} (rotated about the pivot axis by the tilt difference), into
     * {@code out} at {@code off}.
     */
    public void ride(int hive, double sRef, double s, double xP, double yP, double zP, double[] out, int off) {
        double py = FieldConfig.FIELD_SIZE_M / 2.0;
        double pz = FieldConfig.HIVE_PIVOT_Z_M;
        double d = phi(s) - phi(sRef);
        double c = StrictMath.cos(d);
        double sn = StrictMath.sin(d);
        double dy = yP - py;
        double dz = zP - pz;
        out[off] = xP;
        out[off + 1] = py + c * dy - sn * dz;
        out[off + 2] = pz + sn * dy + c * dz;
    }
}
