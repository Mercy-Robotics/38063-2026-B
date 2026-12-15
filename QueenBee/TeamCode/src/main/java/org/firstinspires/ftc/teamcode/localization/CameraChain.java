package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The camera chain (LOCALIZATION.md 8.4): the Limelight lens rides the turret and the lift, so its pose in the field is
 * built for each frame from the robot pose, the turret angle, and the lift height at the capture time.
 *
 * <pre>
 * lens in the robot frame:  l(psi, h) = a + Rz(psi) l0 + (0, 0, z0 + h)
 * lens in the field:        C = (x, y, 0) + Rz(theta) l(psi, h)
 * camera axes in the field: R_fc = Rz(theta + yaw0 + psi + dpsiMount) Ry(-(phi0 + dphi)) Rx(rho)
 * image angles of a point:  v = R_fc^T (P - C);  tx = atan2(-v_y, v_x) (right positive);  ty = atan2(v_z, v_x) (up)
 * </pre>
 *
 * {@code a} is the turret axis ({@code QbConfig.Turret.AXIS_X_M}, {@code AXIS_Y_M}); {@code l0} and {@code z0} are the
 * lens in the turret frame from {@code QbConfig.Limelight.LENS_*_M}, whose lateral value is the user's fixed 100 mm
 * (decision 8b; the CAD's 95.0 mm is only a note, {@code LENS_CAD_Y_M}); {@code yaw0} is
 * {@code QbConfig.Limelight.YAW_AT_TURRET0_RAD} (the camera looks along the shot, -x at turret 0) and {@code phi0} its
 * pitch {@code PITCH_RAD}. {@code rho} is the image roll the code undoes: 0 when the Limelight UI turns the portrait
 * image upright (the default [VERIFY in the Limelight UI and the Robot Check tilt step]); the mounting roll itself is
 * {@code QbConfig.Limelight.ROLL_RAD}. {@link #predictWithJacobian} gives the analytic Jacobian the tag solve uses
 * (unknowns x, y, theta, dphi). SI; no allocation. Pure Java.
 */
@PortedFrom("skeleton:logic/vision/LimelightGeometry.java")
public final class CameraChain {
    /** One camera pose in the field: the lens point and the camera axes (columns of R_fc: forward, left, up). */
    public static final class CamPose {
        public double xM;
        public double yM;
        public double zM;
        /** Row-major R_fc: column 0 = optical axis (forward), column 1 = image left, column 2 = image up. */
        public final double[] r = new double[9];
    }

    private final double axisXM;
    private final double axisYM;
    private final double lensXM;
    private final double lensYM;
    private final double lensZM;
    private final double yaw0Rad;
    private final double pitch0Rad;
    private final double imageRollRad;
    private double mountYawTrimRad;

    // scratch for predictWithJacobian
    private final double[] dw = new double[3];

    /** The chain from the generated config (fixed 100 mm lateral lens offset) with the image already upright. */
    public static CameraChain fromConfig() {
        return new CameraChain(QbConfig.Turret.AXIS_X_M, QbConfig.Turret.AXIS_Y_M, QbConfig.Limelight.LENS_X_M,
                QbConfig.Limelight.LENS_Y_M, QbConfig.Limelight.LENS_Z_M, QbConfig.Limelight.YAW_AT_TURRET0_RAD,
                QbConfig.Limelight.PITCH_RAD, 0.0);
    }

    /**
     * A chain with explicit geometry (meters, radians): the turret axis in the robot frame, the lens in the turret frame
     * at turret 0 and lift 0, the camera yaw at turret 0, its pitch up, and the image roll to undo.
     */
    public CameraChain(double axisXM, double axisYM, double lensXM, double lensYM, double lensZM, double yaw0Rad,
                       double pitch0Rad, double imageRollRad) {
        this.axisXM = axisXM;
        this.axisYM = axisYM;
        this.lensXM = lensXM;
        this.lensYM = lensYM;
        this.lensZM = lensZM;
        this.yaw0Rad = yaw0Rad;
        this.pitch0Rad = pitch0Rad;
        this.imageRollRad = imageRollRad;
    }

    /** The mount yaw trim (calibrated, 8.9; 0 until measured). */
    public void setMountYawTrimRad(double trimRad) {
        mountYawTrimRad = trimRad;
    }

    /** The image roll this chain undoes (rad). */
    public double imageRollRad() {
        return imageRollRad;
    }

    /** The lens lateral offset from the turret axis at turret 0 (m): the fixed 100 mm (decision 8b). */
    public double lensLateralM() {
        return lensYM;
    }

    /**
     * The lens point and camera axes in the field for a robot pose, turret angle, lift height, and pitch error.
     */
    public void cameraInField(double xM, double yM, double hRad, double turretRad, double liftM, double dPitchRad,
                              CamPose out) {
        double cp = StrictMath.cos(turretRad);
        double sp = StrictMath.sin(turretRad);
        double lx = axisXM + cp * lensXM - sp * lensYM;
        double ly = axisYM + sp * lensXM + cp * lensYM;
        double ch = StrictMath.cos(hRad);
        double sh = StrictMath.sin(hRad);
        out.xM = xM + ch * lx - sh * ly;
        out.yM = yM + sh * lx + ch * ly;
        out.zM = lensZM + liftM;
        double alpha = hRad + yaw0Rad + turretRad + mountYawTrimRad;
        double ca = StrictMath.cos(alpha);
        double sa = StrictMath.sin(alpha);
        double beta = pitch0Rad + dPitchRad;
        double cb = StrictMath.cos(beta);
        double sb = StrictMath.sin(beta);
        double cr = StrictMath.cos(imageRollRad);
        double sr = StrictMath.sin(imageRollRad);
        // Rz(alpha) * Ry(-beta) = [[ca cb, -sa, -ca sb], [sa cb, ca, -sa sb], [sb, 0, cb]]... with Ry(-beta) =
        // [[cb, 0, -sb], [0, 1, 0], [sb, 0, cb]]; then times Rx(rho) = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]].
        double m00 = ca * cb;
        double m01 = -sa;
        double m02 = -ca * sb;
        double m10 = sa * cb;
        double m11 = ca;
        double m12 = -sa * sb;
        double m20 = sb;
        double m21 = 0.0;
        double m22 = cb;
        double[] r = out.r;
        r[0] = m00;
        r[1] = m01 * cr + m02 * sr;
        r[2] = -m01 * sr + m02 * cr;
        r[3] = m10;
        r[4] = m11 * cr + m12 * sr;
        r[5] = -m11 * sr + m12 * cr;
        r[6] = m20;
        r[7] = m21 * cr + m22 * sr;
        r[8] = -m21 * sr + m22 * cr;
    }

    /**
     * The image angles (tx right-positive, ty up-positive, rad) of field point {@code p} seen from {@code cam}, into
     * {@code out2}; NaN when the point is behind the camera.
     */
    public static void predictAngles(CamPose cam, double px, double py, double pz, double[] out2) {
        double dx = px - cam.xM;
        double dy = py - cam.yM;
        double dz = pz - cam.zM;
        double[] r = cam.r;
        double vx = r[0] * dx + r[3] * dy + r[6] * dz;
        double vy = r[1] * dx + r[4] * dy + r[7] * dz;
        double vz = r[2] * dx + r[5] * dy + r[8] * dz;
        if (!(vx > 0)) {
            out2[0] = Double.NaN;
            out2[1] = Double.NaN;
            return;
        }
        out2[0] = StrictMath.atan2(-vy, vx);
        out2[1] = StrictMath.atan2(vz, vx);
    }

    /**
     * The image angles of field point {@code p} for the robot pose (x, y, theta), turret, lift, and pitch error, with
     * the analytic Jacobian of (tx, ty) with respect to (x, y, theta, dphi).
     *
     * @param out2  receives tx, ty (rad); NaN when the point is behind the camera
     * @param jac8  receives the 2 x 4 Jacobian, row-major (row 0 = tx, row 1 = ty)
     * @return the slant range from the lens (m)
     */
    public double predictWithJacobian(double xM, double yM, double hRad, double turretRad, double liftM,
                                      double dPitchRad, double px, double py, double pz, double[] out2, double[] jac8) {
        double cp = StrictMath.cos(turretRad);
        double sp = StrictMath.sin(turretRad);
        double lx = axisXM + cp * lensXM - sp * lensYM;
        double ly = axisYM + sp * lensXM + cp * lensYM;
        double ch = StrictMath.cos(hRad);
        double sh = StrictMath.sin(hRad);
        double dx = px - (xM + ch * lx - sh * ly);
        double dy = py - (yM + sh * lx + ch * ly);
        double dz = pz - (lensZM + liftM);
        double alpha = hRad + yaw0Rad + turretRad + mountYawTrimRad;
        double ca = StrictMath.cos(alpha);
        double sa = StrictMath.sin(alpha);
        double beta = pitch0Rad + dPitchRad;
        double cb = StrictMath.cos(beta);
        double sb = StrictMath.sin(beta);
        double cr = StrictMath.cos(imageRollRad);
        double sr = StrictMath.sin(imageRollRad);
        // w = Rz(-alpha) d; u = Ry(beta) w; v = Rx(-rho) u
        double wx = ca * dx + sa * dy;
        double wy = -sa * dx + ca * dy;
        double wz = dz;
        double ux = cb * wx + sb * wz;
        double uy = wy;
        double uz = -sb * wx + cb * wz;
        double vx = ux;
        double vy = cr * uy + sr * uz;
        double vz = -sr * uy + cr * uz;
        double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!(vx > 0)) {
            out2[0] = Double.NaN;
            out2[1] = Double.NaN;
            for (int i = 0; i < 8; i++) {
                jac8[i] = 0.0;
            }
            return range;
        }
        out2[0] = StrictMath.atan2(-vy, vx);
        out2[1] = StrictMath.atan2(vz, vx);
        double nxy = vx * vx + vy * vy;
        double nxz = vx * vx + vz * vz;
        // the derivative of d with respect to theta: -(dC/dtheta) = (sh lx + ch ly, -ch lx + sh ly, 0)
        double ddthx = sh * lx + ch * ly;
        double ddthy = -ch * lx + sh * ly;
        for (int k = 0; k < 4; k++) {
            double dux;
            double duy;
            double duz;
            if (k == 3) {
                // dphi: du/dbeta = (u_z, 0, -u_x)
                dux = uz;
                duy = 0.0;
                duz = -ux;
            } else {
                double ddx;
                double ddy;
                if (k == 0) {
                    ddx = -1.0;
                    ddy = 0.0;
                } else if (k == 1) {
                    ddx = 0.0;
                    ddy = -1.0;
                } else {
                    ddx = ddthx;
                    ddy = ddthy;
                }
                dw[0] = ca * ddx + sa * ddy;
                dw[1] = -sa * ddx + ca * ddy;
                dw[2] = 0.0;
                if (k == 2) {
                    // dw/dalpha = (w_y, -w_x, 0), alpha moves one for one with theta
                    dw[0] += wy;
                    dw[1] -= wx;
                }
                dux = cb * dw[0] + sb * dw[2];
                duy = dw[1];
                duz = -sb * dw[0] + cb * dw[2];
            }
            double dvx = dux;
            double dvy = cr * duy + sr * duz;
            double dvz = -sr * duy + cr * duz;
            jac8[k] = (vy * dvx - vx * dvy) / nxy;
            jac8[4 + k] = (vx * dvz - vz * dvx) / nxz;
        }
        return range;
    }
}
