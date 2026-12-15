package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Kalman3;

/**
 * The pose uncertainty (LOCALIZATION.md 7.1, 7.2, 7.5, 7.6): a 3 x 3 covariance {@code P} of the best pose at the
 * robot's current position (field frame F; x, y in meters, heading in radians), because the pinned estimator has no
 * covariance readback (request G38: remove this class's publishing when a pin publishes the estimator's own pose
 * uncertainty). It never moves the pose by itself: {@link RangeLayer} moves {@code T} and updates
 * {@code P} through the same {@link Kalman3}.
 *
 * <pre>
 * odometry delta:  do = p_o(k) - p_o(k-1), dth = wrap(theta_o(k) - theta_o(k-1)), ds = |do|
 * field delta:     df = Rz(dTheta_T) do
 * Jacobian:        F = [[1, 0, -df_y], [0, 1, df_x], [0, 0, 1]]
 * process noise:   Q_xy = Rz(theta) diag(k_al^2 ds, k_cr^2 ds) Rz(theta)^T
 *                  Q_th = k_turn^2 |dth| + k_hd^2 ds + k_ht^2 dt_moving
 *                  + while TILTED or TILT_UNKNOWN: (ds * tiltFactor)^2 on x and y, (K_TILT_HEADING * ds)^2 on heading
 * P <- F P F^T + Q, then the floors (5 mm, 0.05 deg)
 * </pre>
 *
 * A still robot's covariance does not grow ({@code ds = 0}, {@code dth = 0}, and {@code dt_moving} counts only while
 * moving). No allocation after construction. Pure Java.
 */
public final class PoseUncertainty {
    private final double[] p = new double[9];
    private final double[] f = new double[9];
    private final double[] q = new double[9];
    private final double[] scratch3 = new double[3];
    private final Kalman3 k3;

    private double kAlong = 0.015;
    private double kCross = 0.010;
    private double kTurn = 0.003;
    private double kHeadDist = 0.001;
    private double kHeadTime;
    private double kTiltHeading = 0.02;
    private double posFloorM = 0.005;
    private double headFloorRad = StrictMath.toRadians(0.05);
    private double noiseScale = 1.0;
    private double headingNoiseScale = 1.0;

    public PoseUncertainty(Kalman3 k3) {
        this.k3 = k3;
    }

    /** The process-noise terms (LOCALIZATION.md 7.2 and 6.5; {@code QbTuning.Loc} K_*). */
    public void setNoise(double kAlong, double kCross, double kTurn, double kHeadDist, double kHeadTime,
                         double kTiltHeading) {
        this.kAlong = kAlong;
        this.kCross = kCross;
        this.kTurn = kTurn;
        this.kHeadDist = kHeadDist;
        this.kHeadTime = kHeadTime;
        this.kTiltHeading = kTiltHeading;
    }

    /** The floors (7.5): position sigma (m) and heading sigma (rad). */
    public void setFloors(double posFloorM, double headFloorRad) {
        this.posFloorM = posFloorM;
        this.headFloorRad = headFloorRad;
    }

    /**
     * Multipliers on the process noise this loop: {@code all} on every term ({@code PINPOINT_RATE} out of band: 4, 6.2)
     * and {@code heading} on the heading terms (IMU heading mode: 4, 6.4).
     */
    public void setNoiseScale(double all, double heading) {
        noiseScale = all;
        headingNoiseScale = heading;
    }

    /**
     * The start covariance (7.6): in wall axes, {@code sNormM} along the wall normal (direction {@code wallNormalRad}),
     * {@code sAlongM} along the wall, and {@code sHRad} in heading, turned into field axes.
     */
    public void reset(double sNormM, double sAlongM, double sHRad, double wallNormalRad) {
        double c = StrictMath.cos(wallNormalRad);
        double s = StrictMath.sin(wallNormalRad);
        double vn = sNormM * sNormM;
        double va = sAlongM * sAlongM;
        Kalman3.diag(p, c * c * vn + s * s * va, s * s * vn + c * c * va, sHRad * sHRad);
        p[1] = c * s * (vn - va);
        p[3] = p[1];
        applyFloors();
    }

    /** Sets {@code P} to diag(sx^2, sy^2, sh^2) (a re-seed, a first lock). */
    public void resetDiagonal(double sxM, double syM, double sHRad) {
        Kalman3.diag(p, sxM * sxM, syM * syM, sHRad * sHRad);
        applyFloors();
    }

    /** Sets {@code P} from a full covariance (row-major); the floors still hold. */
    public void set(double[] cov9) {
        Kalman3.copy(cov9, p);
        Kalman3.symmetrize(p);
        applyFloors();
    }

    /**
     * One predict step from the odometry delta (odometry frame).
     *
     * @param dxOdoM          odometry x change since the last loop (m)
     * @param dyOdoM          odometry y change (m)
     * @param dHRad           odometry heading change (rad, wrapped)
     * @param dtMovingS       this loop's dt when the robot moved, else 0
     * @param tiltFactor      min(1, tilt / TILT_FULL_DEG) while TILTED, 1 for TILT_UNKNOWN, 0 when LEVEL (6.5)
     * @param offsetHeadingRad the heading part of {@code T} (turns the odometry delta into the field)
     * @param headingRad      the best heading now (turns the robot-axis noise into the field)
     */
    public void predict(double dxOdoM, double dyOdoM, double dHRad, double dtMovingS, double tiltFactor,
                        double offsetHeadingRad, double headingRad) {
        double ds = Math.sqrt(dxOdoM * dxOdoM + dyOdoM * dyOdoM);
        double ct = StrictMath.cos(offsetHeadingRad);
        double st = StrictMath.sin(offsetHeadingRad);
        double dfx = ct * dxOdoM - st * dyOdoM;
        double dfy = st * dxOdoM + ct * dyOdoM;
        Kalman3.diag(f, 1.0, 1.0, 1.0);
        f[2] = -dfy;
        f[5] = dfx;
        double c = StrictMath.cos(headingRad);
        double s = StrictMath.sin(headingRad);
        double va = kAlong * kAlong * ds * noiseScale;
        double vc = kCross * kCross * ds * noiseScale;
        double vh = (kTurn * kTurn * Math.abs(dHRad) + kHeadDist * kHeadDist * ds + kHeadTime * kHeadTime * dtMovingS)
                * noiseScale * headingNoiseScale;
        double tilt = Math.max(0.0, Math.min(1.0, tiltFactor));
        double vTilt = tilt > 0 ? (ds * tilt) * (ds * tilt) : 0.0;
        double vTiltH = tilt > 0 ? (kTiltHeading * ds) * (kTiltHeading * ds) : 0.0;
        Kalman3.diag(q, c * c * va + s * s * vc + vTilt, s * s * va + c * c * vc + vTilt, vh + vTiltH);
        q[1] = c * s * (va - vc);
        q[3] = q[1];
        k3.predict(p, f, q);
        applyFloors();
    }

    /**
     * A tag accept (7.3): an uncertainty-only update with the same R the estimator got (variances, m^2 and rad^2),
     * applied as three independent 1-axis updates; it never moves the pose. A NaN or infinite variance skips that axis.
     */
    public void tagAccepted(double rxM2, double ryM2, double rhRad2) {
        if (rxM2 > 0 && !Double.isInfinite(rxM2)) {
            k3.update1(p, 1, 0, 0, rxM2, 0.0, scratch3);
        }
        if (ryM2 > 0 && !Double.isInfinite(ryM2)) {
            k3.update1(p, 0, 1, 0, ryM2, 0.0, scratch3);
        }
        if (rhRad2 > 0 && !Double.isInfinite(rhRad2)) {
            k3.update1(p, 0, 0, 1, rhRad2, 0.0, scratch3);
        }
        applyFloors();
    }

    /** Adds diag(sx^2, sy^2, sh^2) (a reset jump, a hand-off, a not-READY gap). */
    public void inflate(double sxM, double syM, double sHRad) {
        p[0] += sxM * sxM;
        p[4] += syM * syM;
        p[8] += sHRad * sHRad;
    }

    /** The live covariance (row-major 9); {@link RangeLayer} updates it in place. */
    double[] matrix() {
        return p;
    }

    /** Re-applies the floors (after an update). */
    void applyFloors() {
        Kalman3.floor(p, posFloorM * posFloorM, posFloorM * posFloorM, headFloorRad * headFloorRad);
    }

    /** Copies {@code P} into {@code out9}. */
    public void covariance(double[] out9) {
        Kalman3.copy(p, out9);
    }

    public double sigmaXM() {
        return Math.sqrt(p[0]);
    }

    public double sigmaYM() {
        return Math.sqrt(p[4]);
    }

    public double sigmaHeadingRad() {
        return Math.sqrt(p[8]);
    }

    /** The position sigma along the worst axis (m): the square root of the larger eigenvalue of the 2 x 2 block. */
    public double sigmaPosMaxM() {
        double a = p[0];
        double b = 0.5 * (p[1] + p[3]);
        double d = p[4];
        double tr = 0.5 * (a + d);
        double disc = Math.sqrt(Math.max(0.0, 0.25 * (a - d) * (a - d) + b * b));
        return Math.sqrt(tr + disc);
    }

    /** The variance along a unit direction (cos, sin) in the field (m^2). */
    public double varianceAlong(double ux, double uy) {
        return ux * ux * p[0] + uy * uy * p[4] + ux * uy * (p[1] + p[3]);
    }
}
