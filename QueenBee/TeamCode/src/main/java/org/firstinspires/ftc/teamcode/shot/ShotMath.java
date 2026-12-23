package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/** Angle and clamp helpers of the shot solver. */
final class ShotMath {
    private ShotMath() {
    }

    static double limit(double x, double max) {
        return x > max ? max : (x < -max ? -max : x);
    }

    static double clampTurret(double psi) {
        return limit(psi, QbConfig.Turret.SOFT_LIMIT_RAD);
    }

    static double wrap(double a) {
        double r = a % (2.0 * Math.PI);
        if (r > Math.PI) {
            r -= 2.0 * Math.PI;
        } else if (r < -Math.PI) {
            r += 2.0 * Math.PI;
        }
        return r;
    }

    /** The one of psi and psi +/- 2 pi inside the soft limits nearest {@code near}; NaN when none is. */
    static double unwrapNear(double psi, double near) {
        double w = wrap(psi);
        double lim = QbConfig.Turret.SOFT_LIMIT_RAD;
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = w + k * 2.0 * Math.PI;
            if (Math.abs(c) <= lim && (Double.isNaN(best) || Math.abs(c - near) < Math.abs(best - near))) {
                best = c;
            }
        }
        return best;
    }

    /** The one of psi and psi +/- 2 pi nearest the current turret, inside the limits or not. */
    static double nearTurret(double psi, ShotInputs in) {
        double near = in.turretValid ? in.turretRad : 0.0;
        double w = wrap(psi);
        double best = w;
        for (int k = -1; k <= 1; k += 2) {
            double c = w + k * 2.0 * Math.PI;
            if (Math.abs(c - near) < Math.abs(best - near)) {
                best = c;
            }
        }
        return best;
    }

    /** Cosine, then sine, into {@code out}: a Taylor series, cheap and bit-identical on every JVM. */
    static void sinCos(double a, double[] out) {
        double q = Math.rint(a / (0.5 * Math.PI));
        double r = a - q * (0.5 * Math.PI);
        double r2 = r * r;
        double s = r * (1.0 - r2 / 6.0 * (1.0 - r2 / 20.0 * (1.0 - r2 / 42.0 * (1.0 - r2 / 72.0 * (1.0 - r2 / 110.0
                * (1.0 - r2 / 156.0 * (1.0 - r2 / 210.0)))))));
        double c = 1.0 - r2 / 2.0 * (1.0 - r2 / 12.0 * (1.0 - r2 / 30.0 * (1.0 - r2 / 56.0 * (1.0 - r2 / 90.0
                * (1.0 - r2 / 132.0 * (1.0 - r2 / 182.0 * (1.0 - r2 / 240.0)))))));
        switch ((int) (((long) q) & 3L)) {
            case 0:
                out[0] = c;
                out[1] = s;
                break;
            case 1:
                out[0] = -s;
                out[1] = c;
                break;
            case 2:
                out[0] = -c;
                out[1] = -s;
                break;
            default:
                out[0] = s;
                out[1] = -c;
        }
    }
}
