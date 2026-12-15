package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * Camera-relative aim and the live Limelight cross-check (SHOT-PHYSICS.md 11.3, 11.4; M4-PLAN.md G23, G27).
 * <p>
 * <b>Aim (11.4).</b> When the fused pose is untrusted but our up CELL's tags were solved within
 * {@code CAM_AIM_MAX_AGE_S} (0.15 s), the solver replaces {@code C - P} with the camera's vector. Localization hands it
 * over as {@code ShotInputs.camAim*}: the lens-to-aim vector in frame F at capture, built from the tag plate vector plus
 * {@code HiveModel}'s tag-to-aim offset ({@link #camAimFromTag}), so both aim paths point at the same spot (7.4). This
 * class moves it from the lens at capture to the predicted release point:
 * <pre>
 * D = camAim + (lens at capture - r_now) - (P - r_now)
 * lens at capture - r_now = -v a + Rz(theta - omega a) (axis + Rz(psi - psiDot a) l0 + (0, 0, z0 + lift))
 * </pre>
 * with {@code a} the capture age, {@code l0}, {@code z0} the lens in the turret frame ({@code QbConfig.Limelight}), and
 * P the solver's predicted release point. The robot's absolute position cancels (only odometry motion since capture
 * and the mechanisms enter), which is why it still works with the position untrusted. {@code TAG_ON_MOVING_CELL}
 * (our HIVE mid-tip) blocks it, and the gate then needs P(make) of at least {@code CAM_AIM_MIN_P}.
 * <p>
 * <b>Cross-check (11.3).</b> With a trusted pose and fresh tags, the fused bearing and range to the aim point are
 * compared with the camera's; past {@code AIM_XCHECK_DEG} (1.5 deg) or {@code AIM_XCHECK_RANGE_M} (0.10 m) the
 * disagreement is flagged and returned as azimuth and range inflation for the error budget, so P(make) drops honestly.
 * <p>
 * Pure Java, SI, field frame; allocation-free.
 */
public final class CameraRelativeAim {
    private final ShotParams p;
    private final double axisXM;
    private final double axisYM;
    private final double lensXM;
    private final double lensYM;
    private final double lensZM;

    // scratch
    private final Vec3 lens = new Vec3();
    private final Vec3 cam = new Vec3();

    /** The last cross-check: the two paths agree, and the inflations it hands the budget (rad, m; 0 when agreed). */
    public boolean agree = true;
    public double bearingDiffRad;
    public double rangeDiffM;
    public double extraAzRad;
    public double extraRangeM;

    public CameraRelativeAim(ShotParams params) {
        this(params, QbConfig.Turret.AXIS_X_M, QbConfig.Turret.AXIS_Y_M, QbConfig.Limelight.LENS_X_M,
                QbConfig.Limelight.LENS_Y_M, QbConfig.Limelight.LENS_Z_M);
    }

    /** With explicit geometry (the turret axis in the robot frame; the lens in the turret frame at lift 0). */
    public CameraRelativeAim(ShotParams params, double axisXM, double axisYM, double lensXM, double lensYM,
                             double lensZM) {
        this.p = params;
        this.axisXM = axisXM;
        this.axisYM = axisYM;
        this.lensXM = lensXM;
        this.lensYM = lensYM;
        this.lensZM = lensZM;
    }

    /** Our CELL's tag vector is usable: seen, fresh, finite, and the HIVE not mid-tip. */
    public boolean fresh(ShotInputs in) {
        return in.cellTagsVisible && !in.hiveMidTip && in.camAgeS >= 0.0 && in.camAgeS <= p.camAimMaxAgeS
                && Double.isFinite(in.camAimX) && Double.isFinite(in.camAimY) && Double.isFinite(in.camAimZ);
    }

    /** Camera-relative aim replaces the field-frame aim: the pose is untrusted and the tag vector is fresh. */
    public boolean active(ShotInputs in) {
        return !in.poseTrusted && fresh(in);
    }

    /**
     * The release-to-aim vector D from the camera (into {@code out}) for a predicted release point P (frame F, built
     * from the same pose as {@code in.xM, in.yM}). False (out zeroed) when the tag vector is not {@link #fresh} or the
     * motion is unusable.
     */
    public boolean aimVector(ShotInputs in, double releaseX, double releaseY, double releaseZ, Vec3 out) {
        out.zero();
        if (!fresh(in) || !in.velocityValid || !in.turretValid) {
            return false;
        }
        lensAtCapture(in, lens); // relative to the robot position now
        out.set(in.camAimX + lens.x - (releaseX - in.xM), in.camAimY + lens.y - (releaseY - in.yM),
                in.camAimZ + lens.z - releaseZ);
        return out.isFinite();
    }

    /**
     * The lens at capture relative to the robot's position now ({@code z} absolute), pushed back by the odometry motion
     * since capture (11.4).
     */
    public void lensAtCapture(ShotInputs in, Vec3 out) {
        double a = in.camAgeS;
        double th = in.thetaRad - in.omegaRadPerS * a;
        double psi = in.turretRad - in.turretRateRadPerS * a;
        double lift = in.liftKnown ? in.liftM : 0.0;
        double cp = StrictMath.cos(psi);
        double sp = StrictMath.sin(psi);
        double bx = axisXM + cp * lensXM - sp * lensYM;
        double by = axisYM + sp * lensXM + cp * lensYM;
        double ct = StrictMath.cos(th);
        double st = StrictMath.sin(th);
        out.set(-in.vxMps * a + ct * bx - st * by, -in.vyMps * a + st * bx + ct * by, lensZM + lift);
    }

    /**
     * The lens in frame F for a robot pose and the mechanisms (tests and localization's side of {@link #camAimFromTag}).
     */
    public void lensInField(double xM, double yM, double thetaRad, double turretRad, double liftM, Vec3 out) {
        double cp = StrictMath.cos(turretRad);
        double sp = StrictMath.sin(turretRad);
        double bx = axisXM + cp * lensXM - sp * lensYM;
        double by = axisYM + sp * lensXM + cp * lensYM;
        double ct = StrictMath.cos(thetaRad);
        double st = StrictMath.sin(thetaRad);
        out.set(xM + ct * bx - st * by, yM + st * bx + ct * by, lensZM + liftM);
    }

    /**
     * The camera-to-aim vector localization hands over: the lens-to-tag-plate vector (frame F, from the tag solve) plus
     * {@code HiveModel.tagToAimField} (G27).
     */
    public static void camAimFromTag(Vec3 lensToTagPlate, Vec3 tagToAimField, Vec3 out) {
        out.add(lensToTagPlate, tagToAimField);
    }

    /**
     * The live cross-check (11.3) of the fused vector {@code C - P} against the camera's, for a release point P and aim
     * C: sets {@link #agree}, the differences, and the inflations. Agrees (no inflation) when the tag vector is not
     * fresh.
     */
    public boolean crossCheck(ShotInputs in, double releaseX, double releaseY, double releaseZ, double cx, double cy,
                              double cz) {
        agree = true;
        bearingDiffRad = 0.0;
        rangeDiffM = 0.0;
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
        // the angle between the two horizontal vectors (no wrap issue: atan2 of cross and dot)
        bearingDiffRad = StrictMath.atan2(fx * cam.y - fy * cam.x, fx * cam.x + fy * cam.y);
        rangeDiffM = rc - rf;
        agree = Math.abs(bearingDiffRad) <= p.aimXcheckRad && Math.abs(rangeDiffM) <= p.aimXcheckRangeM;
        if (!agree) {
            extraAzRad = Math.abs(bearingDiffRad);
            extraRangeM = Math.abs(rangeDiffM);
        }
        return agree;
    }
}
