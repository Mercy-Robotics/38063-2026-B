package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The pose views: Pedro's pose and the driver's field-centric heading. Pedro's view follows the odometry and slews toward
 * the best pose, so a correction never jumps it during a path; between paths a large error snaps it. Tags, walls, and
 * anchors never move the driver's heading: only {@link #setDriverForward} does.
 */
public final class PoseViews {
    private double slewMps = 0.0508;
    private double slewRadPerS = StrictMath.toRadians(5.0);
    private double snapM = 0.15;
    private double snapRad = StrictMath.toRadians(5.0);

    private boolean init;
    private double pedX;
    private double pedY;
    private double pedH;
    private double pedVx;
    private double lastOdoX;
    private double lastOdoY;
    private double lastOdoH;
    private boolean snappedThisLoop;
    private double driverOffsetRad;
    private double lastDriverSourceRad;

    /** The slew and snap limits (m/s, rad/s, m, rad). */
    public void setLimits(double slewMps, double slewRadPerS, double snapM, double snapRad) {
        this.slewMps = slewMps;
        this.slewRadPerS = slewRadPerS;
        this.snapM = snapM;
        this.snapRad = snapRad;
    }

    /** The next update starts Pedro's view at the best pose. */
    public void reset() {
        init = false;
    }

    /**
     * One loop.
     *
     * @param odoVx           odometry-frame velocity
     * @param following       Pedro is following a path (no snap)
     * @param driverSourceRad the heading the driver's view follows: the odometry's, or the IMU's in IMU mode
     */
    public void update(double bestX, double bestY, double bestH, double odoX, double odoY, double odoH, double odoVx,
                       double odoVy, double dtS, boolean following, double driverSourceRad) {
        snappedThisLoop = false;
        lastDriverSourceRad = driverSourceRad;
        if (!init) {
            pedX = bestX;
            pedY = bestY;
            pedH = bestH;
            init = true;
            snappedThisLoop = true;
        } else {
            double rot = pedH - lastOdoH;
            double c = StrictMath.cos(rot);
            double s = StrictMath.sin(rot);
            double dx = odoX - lastOdoX;
            double dy = odoY - lastOdoY;
            pedX += c * dx - s * dy;
            pedY += s * dx + c * dy;
            pedH = Angles.normalize(pedH + Angles.normalize(odoH - lastOdoH));
            double ex = bestX - pedX;
            double ey = bestY - pedY;
            double eh = Angles.normalize(bestH - pedH);
            double exy = Math.sqrt(ex * ex + ey * ey);
            if (!following && (exy > snapM || Math.abs(eh) > snapRad)) {
                pedX = bestX;
                pedY = bestY;
                pedH = bestH;
                snappedThisLoop = true;
            } else {
                double maxStep = slewMps * Math.max(0.0, dtS);
                if (exy > maxStep && exy > 0) {
                    ex *= maxStep / exy;
                    ey *= maxStep / exy;
                }
                double maxTurn = slewRadPerS * Math.max(0.0, dtS);
                if (eh > maxTurn) {
                    eh = maxTurn;
                } else if (eh < -maxTurn) {
                    eh = -maxTurn;
                }
                pedX += ex;
                pedY += ey;
                pedH = Angles.normalize(pedH + eh);
            }
        }
        double rot = pedH - odoH;
        pedVx = StrictMath.cos(rot) * odoVx - StrictMath.sin(rot) * odoVy;
        lastOdoX = odoX;
        lastOdoY = odoY;
        lastOdoH = odoH;
    }

    public void setDriverForward(double fieldHeadingRad, double driverSourceRad) {
        driverOffsetRad = Angles.normalize(fieldHeadingRad - driverSourceRad);
        lastDriverSourceRad = driverSourceRad;
    }

    public double driverHeadingRad() {
        return Angles.normalize(lastDriverSourceRad + driverOffsetRad);
    }

    public double pedroXM() {
        return pedX;
    }

    public double pedroYM() {
        return pedY;
    }

    public double pedroHeadingRad() {
        return pedH;
    }

    public double pedroVxMps() {
        return pedVx;
    }

    /** The view snapped (or started) this loop. */
    public boolean snappedThisLoop() {
        return snappedThisLoop;
    }
}
