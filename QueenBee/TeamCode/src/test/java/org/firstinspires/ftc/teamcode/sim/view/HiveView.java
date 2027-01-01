package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;

/**
 * HIVE pose for the view: the pivot (manual TU13 9.6) turned about +x_P by {@code -s * halfSwing}; s = +1 lifts the
 * audience CELL. {@code -Dqb.hiveHalfSwingDeg} overrides locally.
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
        double u = (hive == Hives.RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M)
                - FieldConfig.FIELD_SIZE_M / 2.0;
        out[0] = SimTruth.fieldX(u, 0.0);
        out[1] = SimTruth.fieldY(u, 0.0);
        out[2] = SimTruth.pivotZ;
    }

    /** The tilt about +x_P for tip state {@code s} (rad). */
    public double phi(double s) {
        return -s * halfSwingRad;
    }

    /** Viewer-contract HIVE angle (rad) for tip state {@code s}; AUD UP is -0.5236. */
    public double angle(double s) {
        return phi(s) + 0.0; // level is +0.0, not -0.0
    }

    /** HIVE pose in frame A: x, y, z, then quaternion w, x, y, z into {@code out}. */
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
