package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;

/**
 * The range layer: it owns the correction offset {@code T} that turns the odometry pose into the field
 * ({@code best = T o odo}) and moves it with the updates the pinned estimator cannot take (walls, contact anchors, the IMU
 * heading), each a 1- or 2-row Kalman update on {@link PoseUncertainty}'s covariance.
 * <p>
 * The arithmetic order matters: with no update the best pose equals {@code OdometryOnlyPose} bit for bit. After an APPLY
 * fold the next loop takes no range update, so the estimator absorbs the fold cleanly.
 */
public final class RangeLayer {
    /** An absolute innovation limit and a chi-square limit (infinite = none), each with its reason. */
    public static final class Gate {
        /** For two rows, the larger |nu| counts. */
        public double absLimit = Double.POSITIVE_INFINITY;
        public RejectReason absReason = RejectReason.NONE;
        public double chiLimit = Double.POSITIVE_INFINITY;
        public RejectReason chiReason = RejectReason.NONE;

        public Gate set(double absLimit, RejectReason absReason, double chiLimit, RejectReason chiReason) {
            this.absLimit = absLimit;
            this.absReason = absReason;
            this.chiLimit = chiLimit;
            this.chiReason = chiReason;
            return this;
        }
    }

    private final PoseUncertainty u;
    private final Kalman3 k3;
    private final double[] delta3 = new double[3];
    /** The rows of an (x, y) update. */
    private static final double[] H_XY = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0};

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
    }

    /** Sets this loop's odometry pose (odometry frame). */
    public void beginLoop(double odoX, double odoY, double odoH) {
        ox = odoX;
        oy = odoY;
        oh = odoH;
        blocked = blockNext;
        blockNext = false;
    }

    /** Sets {@code T} so the best pose at this loop's odometry pose is (x, y, h). */
    public void seed(double xM, double yM, double hRad) {
        offH = Angles.normalize(hRad - oh);
        offCos = StrictMath.cos(offH);
        offSin = StrictMath.sin(offH);
        offX = xM - (offCos * ox - offSin * oy);
        offY = yM - (offSin * ox + offCos * oy);
        seeded = true;
    }

    public boolean seeded() {
        return seeded;
    }

    /** True on the loop after an APPLY fold: no range update may land. */
    public boolean blockedThisLoop() {
        return blocked;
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

    /** {@code T} applied to any odometry pose, into {@code out3}. */
    public void toField(double odoX, double odoY, double odoH, double[] out3) {
        out3[0] = offX + offCos * odoX - offSin * odoY;
        out3[1] = offY + offSin * odoX + offCos * odoY;
        out3[2] = Angles.normalize(odoH + offH);
    }

    /** Turns an odometry-frame vector into the field. */
    public void rotate(double vx, double vy, double[] out2) {
        out2[0] = offCos * vx - offSin * vy;
        out2[1] = offSin * vx + offCos * vy;
    }

    public double odoX() {
        return ox;
    }

    public double odoY() {
        return oy;
    }

    public double odoH() {
        return oh;
    }

    public double offsetHeadingRad() {
        return offH;
    }

    /** Moves the best pose by (dx, dy, dh); the heading part turns about the robot, not about the odometry origin. */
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
    }

    /**
     * A one-row update: {@code nu = z - zHat}, row {@code h}, variance {@code r}. On accept it moves {@code T} and
     * {@code P} and returns true.
     */
    public boolean update1(double z, double zHat, double h0, double h1, double h2, double r, Gate g,
                           UpdateRecord rec) {
        double[] p = u.matrix();
        double nu = z - zHat;
        rec.dof = 1;
        rec.nu = nu;
        double s = Kalman3.rowVariance(p, h0, h1, h2) + r;
        double d2 = s > 0 ? nu * nu / s : Double.NaN;
        rec.d2 = d2;
        if (blocked || !seeded || Double.isNaN(nu) || Double.isInfinite(nu)) {
            rec.accepted = false;
            return false;
        }
        if (Math.abs(nu) > g.absLimit) {
            rec.reject(g.absReason);
            return false;
        }
        if (!(d2 <= g.chiLimit)) {
            rec.reject(g.chiReason);
            return false;
        }
        k3.update1(p, h0, h1, h2, r, nu, delta3);
        u.applyFloors();
        apply(rec);
        return true;
    }

    /** A two-row update on (x, y) with the 2 x 2 covariance {@code r4}. */
    public boolean update2(double nuX, double nuY, double[] r4, Gate g, UpdateRecord rec) {
        double[] p = u.matrix();
        rec.dof = 2;
        rec.nu = nuX;
        if (blocked || !seeded || Double.isNaN(nuX) || Double.isNaN(nuY)) {
            rec.accepted = false;
            return false;
        }
        if (Math.max(Math.abs(nuX), Math.abs(nuY)) > g.absLimit) {
            rec.reject(g.absReason);
            return false;
        }
        double s00 = p[0] + r4[0];
        double s01 = p[1] + 0.5 * (r4[1] + r4[2]);
        double s11 = p[4] + r4[3];
        double det = s00 * s11 - s01 * s01;
        double d2 = det > 0 ? (nuX * (s11 * nuX - s01 * nuY) + nuY * (s00 * nuY - s01 * nuX)) / det : Double.NaN;
        rec.d2 = d2;
        if (!(d2 <= g.chiLimit)) {
            rec.reject(g.chiReason);
            return false;
        }
        k3.update2(p, H_XY, r4, nuX, nuY, delta3);
        u.applyFloors();
        apply(rec);
        return true;
    }

    private void apply(UpdateRecord rec) {
        rec.accepted = true;
        rec.reason = RejectReason.NONE;
        rec.dxM = delta3[0];
        rec.dyM = delta3[1];
        rec.dHRad = delta3[2];
        correct(delta3[0], delta3[1], delta3[2]);
    }

    /** Folds the estimator's correction (frame F) into {@code T} and blocks the next loop's range updates. */
    public void foldEstimatorCorrection(double dxM, double dyM, double dHRad) {
        correct(dxM, dyM, dHRad);
        blockNext = true;
    }
}
