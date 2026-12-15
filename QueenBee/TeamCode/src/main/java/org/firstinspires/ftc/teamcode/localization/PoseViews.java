package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The pose views consumers read (LOCALIZATION.md 11): the Pedro view (11.3) and the driver's field-centric heading
 * (11.6). The solver view is the best pose itself, unslewed ({@code PoseState}).
 *
 * <pre>
 * each loop:  p_ped <- p_ped + Rz(theta_ped - theta_o) * do;   theta_ped <- theta_ped + dth     (follow the odometry)
 *             e = best - pedro;  p_ped += clamp(e_xy, PEDRO_SLEW_MPS * dt);  theta_ped += clamp(e_th, PEDRO_SLEW * dt)
 * velocity:   v_ped = Rz(theta_ped - theta_o) * v_odo
 * </pre>
 *
 * Pedro never sees a jump: between paths (not following) an error over {@code snapM} or {@code snapRad} snaps the view
 * to the best pose; during a path it keeps slewing. The driver heading is {@code theta_o + c_drv}: tags, walls, and
 * anchors never move it (StarterBot and 9143-A rule); only {@link #setDriverForward} (INIT confirm, hand-off, the
 * driver's View hold) and the IMU heading mode (6.4, the caller passes the IMU heading as the source) do. No allocation.
 * Pure Java.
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
    private double pedVy;
    private double lastOdoX;
    private double lastOdoY;
    private double lastOdoH;
    private boolean snappedThisLoop;
    private double driverOffsetRad;
    private double lastDriverSourceRad;

    /** The slew and snap limits (m/s, rad/s, m, rad), from {@code QbTuning.Loc} through the view. */
    public void setLimits(double slewMps, double slewRadPerS, double snapM, double snapRad) {
        this.slewMps = slewMps;
        this.slewRadPerS = slewRadPerS;
        this.snapM = snapM;
        this.snapRad = snapRad;
    }

    /** Forgets the Pedro view: the next update starts it at the best pose (a seed, a re-seed). */
    public void reset() {
        init = false;
    }

    /**
     * One loop.
     *
     * @param odoX            this loop's odometry pose in the odometry frame (m)
     * @param odoVx           odometry-frame velocity (m/s)
     * @param dtS             the loop's capped dt
     * @param following       Pedro is following a path (no snap)
     * @param driverSourceRad the heading the driver's view follows: the odometry heading, or the IMU heading in IMU mode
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
        double c = StrictMath.cos(rot);
        double s = StrictMath.sin(rot);
        pedVx = c * odoVx - s * odoVy;
        pedVy = s * odoVx + c * odoVy;
        lastOdoX = odoX;
        lastOdoY = odoY;
        lastOdoH = odoH;
    }

    /** Sets the driver's forward: the field heading the driver's "up" points along now. */
    public void setDriverForward(double fieldHeadingRad, double driverSourceRad) {
        driverOffsetRad = Angles.normalize(fieldHeadingRad - driverSourceRad);
        lastDriverSourceRad = driverSourceRad;
    }

    /** The driver's field-centric heading ({@code theta_source + c_drv}). */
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

    public double pedroVyMps() {
        return pedVy;
    }

    /** The view snapped (or started) this loop. */
    public boolean snappedThisLoop() {
        return snappedThisLoop;
    }
}
