package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * Aim from the camera's own tag vector. With an untrusted pose and fresh tags on our CELL it replaces the field-frame
 * aim: the robot's position cancels, and only the odometry since the capture enters. With a trusted pose it
 * cross-checks the fused aim, and a disagreement inflates the error budget. SI, frame F.
 */
public final class CameraRelativeAim {
    private final ShotParams p;

    private final Vec3 lens = new Vec3();
    private final Vec3 cam = new Vec3();

    /** The last cross-check, and the spread it adds to the budget (0 when it agrees). */
    public boolean agree = true;
    public double extraAzRad;
    public double extraRangeM;

    public CameraRelativeAim(ShotParams params) {
        this.p = params;
    }

    /** Our CELL's tags are seen, fresh, and finite, and the HIVE is not mid-tip. */
    public boolean fresh(ShotInputs in) {
        return in.cellTagsVisible && !in.hiveMidTip && in.camAgeS >= 0.0 && in.camAgeS <= p.camAimMaxAgeS
                && Double.isFinite(in.camAimX) && Double.isFinite(in.camAimY) && Double.isFinite(in.camAimZ);
    }

    /** The camera's aim replaces the field-frame aim. */
    public boolean active(ShotInputs in) {
        return !in.poseTrusted && fresh(in);
    }

    /**
     * The vector from a predicted release point to the aim point. False (and zero) when the tags are not {@link #fresh}
     * or the motion is unknown.
     */
    public boolean aimVector(ShotInputs in, double releaseX, double releaseY, double releaseZ, Vec3 out) {
        out.zero();
        if (!fresh(in) || !in.velocityValid || !in.turretValid) {
            return false;
        }
        lensAtCapture(in, lens);
        out.set(in.camAimX + lens.x - (releaseX - in.xM), in.camAimY + lens.y - (releaseY - in.yM),
                in.camAimZ + lens.z - releaseZ);
        return out.isFinite();
    }

    /** The lens at capture, relative to the robot's position now; z above the floor. */
    public void lensAtCapture(ShotInputs in, Vec3 out) {
        double a = in.camAgeS;
        double th = in.thetaRad - in.omegaRadPerS * a;
        double psi = in.turretRad - in.turretRateRadPerS * a;
        double lift = in.liftKnown ? in.liftM : 0.0;
        double cp = StrictMath.cos(psi);
        double sp = StrictMath.sin(psi);
        double bx = QbConfig.Turret.AXIS_X_M + cp * QbConfig.Limelight.LENS_X_M - sp * QbConfig.Limelight.LENS_Y_M;
        double by = QbConfig.Turret.AXIS_Y_M + sp * QbConfig.Limelight.LENS_X_M + cp * QbConfig.Limelight.LENS_Y_M;
        double ct = StrictMath.cos(th);
        double st = StrictMath.sin(th);
        out.set(-in.vxMps * a + ct * bx - st * by, -in.vyMps * a + st * bx + ct * by,
                QbConfig.Limelight.LENS_Z_M + lift);
    }

    /** Compares the fused aim (release point to {@code cx, cy, cz}) with the camera's. True without fresh tags. */
    public boolean crossCheck(ShotInputs in, double releaseX, double releaseY, double releaseZ, double cx, double cy,
                              double cz) {
        agree = true;
        extraAzRad = 0.0;
        extraRangeM = 0.0;
        if (!aimVector(in, releaseX, releaseY, releaseZ, cam)) {
            return true;
        }
        double fx = cx - releaseX;
        double fy = cy - releaseY;
        double rf = Math.sqrt(fx * fx + fy * fy);
        double rc = cam.normXy();
        if (!(rf > 1e-6) || !(rc > 1e-6)) {
            return true;
        }
        double bearingDiffRad = StrictMath.atan2(fx * cam.y - fy * cam.x, fx * cam.x + fy * cam.y);
        double rangeDiffM = rc - rf;
        agree = Math.abs(bearingDiffRad) <= p.aimXcheckRad && Math.abs(rangeDiffM) <= p.aimXcheckRangeM;
        if (!agree) {
            extraAzRad = Math.abs(bearingDiffRad);
            extraRangeM = Math.abs(rangeDiffM);
        }
        return agree;
    }
}
