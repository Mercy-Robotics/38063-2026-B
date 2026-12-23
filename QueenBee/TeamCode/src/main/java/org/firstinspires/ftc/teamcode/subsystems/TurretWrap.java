package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Cable-wrap logic for the turret (spec-shooter.md 7): floating stop ring at +/-200 deg, soft limits +/-190, idle tracking
 * +/-185. Rule 20: the limits in use come from {@link #softLimit()} and {@link #idleLimit()}, which never let a tuned value reach
 * the hard stop (at most HARD_LIMIT_DEG - SOFT_MARGIN_DEG). The turret has no slip ring, so a bearing must be reached as an
 * angle inside the limits. For a wanted bearing (any wrap) this picks the equivalent angle (bearing + k x 360) that is inside
 * the limit and closest to where the turret is now.
 * Bearings near +/-180 have two answers (170 to 190 overlap); the nearer one wins, so the turret never unwinds without need.
 * A pick more than {@link QbTuning.Turret#FLIP_DEG} away is a flip (no fire until it settles). Pure Java.
 */
@PortedFrom("skeleton:logic/turret/TurretWrap.java")
public final class TurretWrap {
    /** A target change bigger than this is a flip (no fire until settled). */
    public static final double FLIP_DEG = 90.0;
    /** Turret soft limit each way (never past 190). */
    public static final double SOFT_LIMIT_DEG = 190.0;
    /** Turret travel limit while idle tracking. */
    public static final double IDLE_LIMIT_DEG = 185.0;
    public static final double HARD_LIMIT_DEG = QbConfig.Turret.HARD_STOP_DEG;
    public static final double SOFT_MARGIN_DEG = QbConfig.Turret.HARD_STOP_DEG - QbConfig.Turret.SOFT_LIMIT_DEG;
    /** Robot-frame shot heading at turret 0 (180 = rearward). */
    public static final double SHOT_FORWARD_AT_ZERO_DEG = 180.0; // VERIFY

    /** A wrap decision. */
    public static final class Target {
        /** Turret angle to command (deg), inside the limit. */
        public final double angleDeg;
        /** True if the wanted bearing could not be reached inside the limit (clamped). */
        public final boolean clamped;
        /** True if the move is a long unwind (a flip). */
        public final boolean flipping;

        Target(double angleDeg, boolean clamped, boolean flipping) {
            this.angleDeg = angleDeg;
            this.clamped = clamped;
            this.flipping = flipping;
        }
    }

    private TurretWrap() {
    }

    /** Wraps any angle into (-180, 180]. */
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
     * @param wantedDeg  wanted turret angle, any wrap
     * @param currentDeg turret angle now (deg, unwrapped, inside the hard stops)
     * @param limitDeg   the limit to use: {@link #softLimit()} for a shot, {@link #idleLimit()} for idle tracking. It is
     *                   clamped to {@link #softLimit()}.
     */
    public static Target choose(double wantedDeg, double currentDeg, double limitDeg) {
        limitDeg = Math.min(Math.abs(limitDeg), softLimit());
        double base = wrap180(wantedDeg);
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = base + 360.0 * k;
            if (c < -limitDeg || c > limitDeg) {
                continue;
            }
            if (Double.isNaN(best) || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) {
                best = c;
            }
        }
        boolean clamped = false;
        if (Double.isNaN(best)) {
            // No equivalent inside the limit (only possible if limit < 180): clamp to the nearer limit.
            best = Math.max(-limitDeg, Math.min(limitDeg, base));
            clamped = true;
        }
        boolean flipping = Math.abs(best - currentDeg) > FLIP_DEG;
        return new Target(best, clamped, flipping);
    }

    /** The soft limit in use (deg): SOFT_LIMIT_DEG, but never closer than SOFT_MARGIN_DEG to the hard stop. */
    public static double softLimit() {
        return Math.min(Math.abs(SOFT_LIMIT_DEG),
                HARD_LIMIT_DEG - SOFT_MARGIN_DEG);
    }

    /** The idle-tracking limit in use (deg): IDLE_LIMIT_DEG, but never past {@link #softLimit()}. */
    public static double idleLimit() {
        return Math.min(Math.abs(IDLE_LIMIT_DEG), softLimit());
    }

    /** Clamps a command to the soft limits (a last guard before the servos). */
    public static double clampSoft(double deg) {
        double l = softLimit();
        return Math.max(-l, Math.min(l, deg));
    }

    /**
     * Turret angle that points the shot at a robot-relative bearing. The shot leaves rearward at turret 0
     * ({@code SHOT_FORWARD_AT_ZERO_DEG} = 180), so turret = bearing - 180.
     *
     * @param bearingDeg target bearing in the robot frame (0 = forward, counter-clockwise positive)
     */
    public static double turretForBearing(double bearingDeg) {
        return wrap180(bearingDeg - SHOT_FORWARD_AT_ZERO_DEG);
    }
}
