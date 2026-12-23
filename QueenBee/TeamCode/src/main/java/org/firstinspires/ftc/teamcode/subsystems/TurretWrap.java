package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The turret has no slip ring, so every bearing must be reached inside the soft limits. For a wanted angle in any wrap,
 * {@link #choose} picks the equivalent nearest the current angle, so the turret never unwinds without need.
 */
public final class TurretWrap {
    public static final double SOFT_LIMIT_DEG = 190.0;
    public static final double HARD_LIMIT_DEG = QbConfig.Turret.HARD_STOP_DEG;
    public static final double SOFT_MARGIN_DEG = QbConfig.Turret.HARD_STOP_DEG - QbConfig.Turret.SOFT_LIMIT_DEG;
    /** Robot-frame shot heading at turret 0. VERIFY */
    public static final double SHOT_FORWARD_AT_ZERO_DEG = 180.0;

    private TurretWrap() {
    }

    /** Into (-180, 180]. */
    public static double wrap180(double deg) {
        double a = deg % 360.0;
        if (a <= -180.0) {
            a += 360.0;
        } else if (a > 180.0) {
            a -= 360.0;
        }
        return a;
    }

    /**
     * The equivalent of {@code wantedDeg} inside +/-{@code limitDeg} nearest {@code currentDeg}, or the nearer limit
     * when none fits. The limit never goes past {@link #softLimit}.
     */
    public static double choose(double wantedDeg, double currentDeg, double limitDeg) {
        double limit = Math.min(Math.abs(limitDeg), softLimit());
        double base = wrap180(wantedDeg);
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = base + 360.0 * k;
            if (c < -limit || c > limit) {
                continue;
            }
            if (Double.isNaN(best) || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) {
                best = c;
            }
        }
        return Double.isNaN(best) ? Math.max(-limit, Math.min(limit, base)) : best;
    }

    /** Never closer than the soft margin to the hard stop (deg). */
    public static double softLimit() {
        return Math.min(Math.abs(SOFT_LIMIT_DEG), HARD_LIMIT_DEG - SOFT_MARGIN_DEG);
    }

    /** The turret angle that points the shot at a robot-frame bearing (0 = forward, counter-clockwise positive). */
    public static double turretForBearing(double bearingDeg) {
        return wrap180(bearingDeg - SHOT_FORWARD_AT_ZERO_DEG);
    }
}
