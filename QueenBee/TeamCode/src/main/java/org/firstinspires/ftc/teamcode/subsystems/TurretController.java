package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Closed loop for the two continuous 25-4 servos on the Through Bore angle: PD plus a static-friction term. Never drives
 * past the soft limits (a command that would push further out is cut to 0). Speed taper (concept-H.md 5 "Soft limits"): within
 * {@link Turret#TAPER_ZONE_DEG} of a soft limit, a command toward that limit is capped at {@link Turret#TAPER_MAX_POWER}, and cut
 * to 0 for any loop the turret is already turning toward the limit faster than {@link Turret#TAPER_MAX_DEG_PER_SEC}, so a hit on
 * the stop (after a wrong zero) is never at full speed. Pure Java.
 */
@PortedFrom(value = "skeleton:logic/turret/TurretController.java", retireIn = "M5")
public final class TurretController {
    private double lastErr = Double.NaN;
    private double lastAngle = Double.NaN;
    private double lastSec;

    public double power(double targetDeg, double angleDeg, double nowSec) {
        double target = TurretWrap.clampSoft(targetDeg);
        double err = target - angleDeg;
        double d = 0.0;
        double speed = 0.0;
        if (!Double.isNaN(lastErr)) {
            double dt = Math.max(1e-3, nowSec - lastSec);
            d = (err - lastErr) / dt;
            speed = (angleDeg - lastAngle) / dt;
        }
        lastErr = err;
        lastAngle = angleDeg;
        lastSec = nowSec;
        double out = Turret.KP * err + Turret.KD * d;
        if (Math.abs(err) > Turret.AIM_TOLERANCE_DEG / 4.0) {
            out += Math.signum(err) * Turret.KS;
        }
        out = Math.max(-Turret.MAX_POWER, Math.min(Turret.MAX_POWER, out));
        return limit(taper(out, angleDeg, speed), angleDeg);
    }

    /**
     * The speed taper near the soft limits: a command toward a limit within {@link Turret#TAPER_ZONE_DEG} of it is capped at
     * {@link Turret#TAPER_MAX_POWER}, and cut to 0 while the turret already turns toward it faster than
     * {@link Turret#TAPER_MAX_DEG_PER_SEC}. Commands away from the limit are untouched.
     *
     * @param speedDegPerSec the measured turret speed (deg/s, positive = increasing angle)
     */
    public static double taper(double power, double angleDeg, double speedDegPerSec) {
        double l = TurretWrap.softLimit();
        double zone = Math.max(0.0, Turret.TAPER_ZONE_DEG);
        boolean towardHigh = power > 0 && angleDeg >= l - zone;
        boolean towardLow = power < 0 && angleDeg <= -l + zone;
        if (!towardHigh && !towardLow) {
            return power;
        }
        double toward = towardHigh ? speedDegPerSec : -speedDegPerSec;
        if (toward > Turret.TAPER_MAX_DEG_PER_SEC) {
            return 0.0;
        }
        double cap = Math.abs(Turret.TAPER_MAX_POWER);
        return Math.max(-cap, Math.min(cap, power));
    }

    /** Cuts any command that pushes past a soft limit. */
    public static double limit(double power, double angleDeg) {
        double l = TurretWrap.softLimit();
        if (angleDeg >= l && power > 0) {
            return 0.0;
        }
        if (angleDeg <= -l && power < 0) {
            return 0.0;
        }
        return power;
    }

    public void reset() {
        lastErr = Double.NaN;
        lastAngle = Double.NaN;
    }
}
