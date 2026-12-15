package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;

/**
 * The range layer (LOCALIZATION.md 7.1, 7.3, 7.4): it owns the correction offset {@code T} that turns the odometry pose
 * into the field ({@code best = T o odo}) and moves it with the updates the pinned estimator cannot take (walls, contact
 * anchors, the IMU heading in IMU mode), each a 1- or 2-row Kalman update in Joseph form on {@link PoseUncertainty}'s
 * covariance. It also takes the start seed, a re-seed, a Pinpoint reset jump, and the APPLY fold of the estimator's
 * correction.
 * <p>
 * {@code T} is (offX, offY, offH) with cached {@code StrictMath} cos and sin, and the pose arithmetic is the M1
 * {@code OdometryOnlyPose} arithmetic operation for operation, so with no update the best pose equals the M1 pose bit
 * for bit. A correction {@code delta} moves the best pose at the robot's current position by exactly {@code delta}
 * (the heading part turns about the robot, not about the odometry origin). After an APPLY fold the next loop takes no
 * range update ({@link #blockedThisLoop()}), so the estimator absorbs the fold cleanly (12.3 item 1). No allocation
 * after construction. Pure Java.
 */
@PortedFrom("skeleton:logic/drive/OdometryCorrection.java")
public final class RangeLayer {
    /** A gate: an absolute innovation limit and a chi-square limit, each with its reason. */
    public static final class Gate {
        /** |nu| above this is refused (Infinity = no limit). For two rows, the larger |nu|. */
        public double absLimit = Double.POSITIVE_INFINITY;
        public RejectReason absReason = RejectReason.NONE;
        /** d2 above this is refused (Infinity = no limit). */
        public double chiLimit = Double.POSITIVE_INFINITY;
        public RejectReason chiReason = RejectReason.NONE;
        /** Compute and log d2 but never refuse on it (the tag d2 rule, 7.4). */
        public boolean chiLogOnly;

        public Gate set(double absLimit, RejectReason absReason, double chiLimit, RejectReason chiReason) {
            this.absLimit = absLimit;
            this.absReason = absReason;
            this.chiLimit = chiLimit;
            this.chiReason = chiReason;
            this.chiLogOnly = false;
            return this;
        }
    }

    private final PoseUncertainty u;
    private final Kalman3 k3;
    private final double[] delta3 = new double[3];
    private final double[] h6 = new double[6];

    private boolean seeded;
    private double offX;
    private double offY;
    private double offH;
    private double offCos = 1.0;
    private double offSin;

    private double ox;
    private double oy;
    private double oh;

    private boolean blockNext;
    private boolean blocked;
    private int updatesThisLoop;

    // the corrections added this loop (best-pose frame), for PoseState.correctionTotal and DriftMeter
    private double loopDx;
    private double loopDy;
    private double loopDh;

    public RangeLayer(PoseUncertainty u, Kalman3 k3) {
        this.u = u;
        this.k3 = k3;
    }

    /** Back to no seed (a new OpMode). */
    public void clear() {
        seeded = false;
        offX = 0.0;
        offY = 0.0;
        offH = 0.0;
        offCos = 1.0;
        offSin = 0.0;
        blockNext = false;
        blocked = false;
        updatesThisLoop = 0;
        loopDx = 0.0;
        loopDy = 0.0;
        loopDh = 0.0;
    }

    /**
     * Step 5 start: this loop's odometry pose (odometry frame, m and rad), and the one-loop block after a fold.
     */
    public void beginLoop(double odoX, double odoY, double odoH) {
        ox = odoX;
        oy = odoY;
        oh = odoH;
        blocked = blockNext;
        blockNext = false;
        updatesThisLoop = 0;
        loopDx = 0.0;
        loopDy = 0.0;
        loopDh = 0.0;
    }

    /** Sets {@code T} so the best pose at this loop's odometry pose is (x, y, h): the M1 seed arithmetic. */
    public void seed(double xM, double yM, double hRad) {
        offH = Angles.normalize(hRad - oh);
        offCos = StrictMath.cos(offH);
        offSin = StrictMath.sin(offH);
        offX = xM - (offCos * ox - offSin * oy);
        offY = yM - (offSin * ox + offCos * oy);
        seeded = true;
    }

    /** True once seeded. */
    public boolean seeded() {
        return seeded;
    }

    /** True on the loop after an APPLY fold: no range update may land (12.3 item 1). */
    public boolean blockedThisLoop() {
        return blocked;
    }

    /** Range updates applied this loop. */
    public int updatesThisLoop() {
        return updatesThisLoop;
    }

    public double bestX() {
        return offX + offCos * ox - offSin * oy;
    }

    public double bestY() {
        return offY + offSin * ox + offCos * oy;
    }

    public double bestH() {
        return Angles.normalize(oh + offH);
    }

    /** {@code T} applied to any odometry pose (for history lookups at a capture time), into {@code out3}. */
    public void toField(double odoX, double odoY, double odoH, double[] out3) {
        out3[0] = offX + offCos * odoX - offSin * odoY;
        out3[1] = offY + offSin * odoX + offCos * odoY;
        out3[2] = Angles.normalize(odoH + offH);
    }

    /** Rotates an odometry-frame vector into the field (for velocities). */
    public void rotate(double vx, double vy, double[] out2) {
        out2[0] = offCos * vx - offSin * vy;
        out2[1] = offSin * vx + offCos * vy;
    }

    /** This loop's odometry pose (odometry frame). */
    public double odoX() {
        return ox;
    }

    public double odoY() {
        return oy;
    }

    public double odoH() {
        return oh;
    }

    public double offsetXM() {
        return offX;
    }

    public double offsetYM() {
        return offY;
    }

    public double offsetHeadingRad() {
        return offH;
    }

    /**
     * Moves the best pose at the robot's current position by (dx, dy, dh): the heading part turns about the robot.
     */
    public void correct(double dxM, double dyM, double dHRad) {
        double bx = bestX() + dxM;
        double by = bestY() + dyM;
        if (dHRad != 0.0) {
            offH = Angles.normalize(offH + dHRad);
            offCos = StrictMath.cos(offH);
            offSin = StrictMath.sin(offH);
        }
        offX = bx - (offCos * ox - offSin * oy);
        offY = by - (offSin * ox + offCos * oy);
        loopDx += dxM;
        loopDy += dyM;
        loopDh += dHRad;
    }

    /**
     * A one-row update: {@code nu = z - zHat}, row {@code h}, variance {@code r}. Gated by {@code g}; on accept moves
     * {@code T} and {@code P}.
     *
     * @return true when applied
     */
    public boolean update1(double z, double zHat, double h0, double h1, double h2, double r, Gate g,
                           UpdateRecord rec) {
        double[] p = u.matrix();
        double nu = z - zHat;
        rec.dof = 1;
        rec.z = z;
        rec.nu = nu;
        rec.rX = h0 != 0 ? r : 0.0;
        rec.rY = h1 != 0 ? r : 0.0;
        rec.rH = h2 != 0 ? r : 0.0;
        rec.pXBefore = p[0];
        rec.pYBefore = p[4];
        rec.pHBefore = p[8];
        double s = Kalman3.rowVariance(p, h0, h1, h2) + r;
        double d2 = s > 0 ? nu * nu / s : Double.NaN;
        rec.d2 = d2;
        if (blocked || !seeded || Double.isNaN(nu) || Double.isInfinite(nu)) {
            rec.accepted = false;
            copyAfter(rec, p);
            return false;
        }
        if (Math.abs(nu) > g.absLimit) {
            rec.reject(g.absReason);
            copyAfter(rec, p);
            return false;
        }
        if (!g.chiLogOnly && !(d2 <= g.chiLimit)) {
            rec.reject(g.chiReason);
            copyAfter(rec, p);
            return false;
        }
        k3.update1(p, h0, h1, h2, r, nu, delta3);
        u.applyFloors();
        apply(rec);
        copyAfter(rec, p);
        return true;
    }

    /**
     * A two-row update on (x, y) (a contact corner, a two-wall fix): {@code nu = (zx - zxHat, zy - zyHat)}, rows
     * {@code (1,0,dcx)} and {@code (0,1,dcy)} (the lever of a point off the robot center), covariance {@code r4}.
     */
    public boolean update2(double nuX, double nuY, double[] r4, double dcx, double dcy, Gate g, UpdateRecord rec) {
        double[] p = u.matrix();
        rec.dof = 2;
        rec.nu = nuX;
        rec.nu2 = nuY;
        rec.rX = r4[0];
        rec.rY = r4[3];
        rec.pXBefore = p[0];
        rec.pYBefore = p[4];
        rec.pHBefore = p[8];
        if (blocked || !seeded || Double.isNaN(nuX) || Double.isNaN(nuY)) {
            rec.accepted = false;
            copyAfter(rec, p);
            return false;
        }
        if (Math.max(Math.abs(nuX), Math.abs(nuY)) > g.absLimit) {
            rec.reject(g.absReason);
            copyAfter(rec, p);
            return false;
        }
        h6[0] = 1.0;
        h6[1] = 0.0;
        h6[2] = dcx;
        h6[3] = 0.0;
        h6[4] = 1.0;
        h6[5] = dcy;
        // d2 first, without changing P: S = H P H^T + R
        double ph00 = p[0] + p[2] * dcx;
        double ph10 = p[3] + p[5] * dcx;
        double ph20 = p[6] + p[8] * dcx;
        double ph01 = p[1] + p[2] * dcy;
        double ph11 = p[4] + p[5] * dcy;
        double ph21 = p[7] + p[8] * dcy;
        double s00 = ph00 + dcx * ph20 + r4[0];
        double s01 = ph01 + dcx * ph21 + 0.5 * (r4[1] + r4[2]);
        double s11 = ph11 + dcy * ph21 + r4[3];
        double det = s00 * s11 - s01 * s01;
        double d2 = det > 0 ? (nuX * (s11 * nuX - s01 * nuY) + nuY * (s00 * nuY - s01 * nuX)) / det : Double.NaN;
        rec.d2 = d2;
        if (!g.chiLogOnly && !(d2 <= g.chiLimit)) {
            rec.reject(g.chiReason);
            copyAfter(rec, p);
            return false;
        }
        k3.update2(p, h6, r4, nuX, nuY, delta3);
        u.applyFloors();
        apply(rec);
        copyAfter(rec, p);
        return true;
    }

    private void apply(UpdateRecord rec) {
        rec.accepted = true;
        rec.reason = RejectReason.NONE;
        rec.dxM = delta3[0];
        rec.dyM = delta3[1];
        rec.dHRad = delta3[2];
        correct(delta3[0], delta3[1], delta3[2]);
        updatesThisLoop++;
    }

    private static void copyAfter(UpdateRecord rec, double[] p) {
        rec.pXAfter = p[0];
        rec.pYAfter = p[4];
        rec.pHAfter = p[8];
    }

    /**
     * A Pinpoint reset jump or a PINPOINT_BACK return (6.2): the odometry pose moved from {@code before} to this loop's
     * pose with no robot motion, so {@code T} is re-taken to keep the best pose where it was (plus an optional heading
     * change {@code dHeadingRad}, e.g. the IMU's turn during a loss).
     */
    public void absorbOdometryJump(double bestXM, double bestYM, double bestHRad) {
        seed(bestXM, bestYM, bestHRad);
    }

    /**
     * Step 5h (APPLY only): folds the estimator's correction, already turned into frame F (m, m, rad), into {@code T}
     * and blocks the next loop's range updates.
     */
    public void foldEstimatorCorrection(double dxM, double dyM, double dHRad) {
        correct(dxM, dyM, dHRad);
        blockNext = true;
    }

    /** The corrections applied this loop (frame F). */
    public double loopDxM() {
        return loopDx;
    }

    public double loopDyM() {
        return loopDy;
    }

    public double loopDHRad() {
        return loopDh;
    }
}
