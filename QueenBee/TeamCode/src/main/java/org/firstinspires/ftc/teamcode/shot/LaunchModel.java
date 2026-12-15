package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * From wheel speed to ball speed and spin (SHOT-PHYSICS.md 5.2, 5.3, 5.8).
 * <p>
 * The robot uses the reduced model, per piece p, with V_m = omega_m r1 the main-wheel surface speed:
 * <pre>
 * V_exit = eta_p V_m
 * eta_p  = eta0 + eta1 (V_m - 7) + eta2 (V_feed - 3.9) + eta3 (V_m - 7)^2 + eta4 (V_m - 7)(V_feed - 3.9)
 * w_b    = spinEta omega_m (r1 - G r2) / (2 r_b)
 * </pre>
 * {@link #wheelFor} is the inverse the solver uses (one quadratic, then 2 Newton steps when eta3 is not 0).
 * {@link #idealExit449} is FRC 449's no-slip dual-wheel model, used only by the fixture tests, the truth sim, and the
 * fit's sanity bound. G, r1, and r2 come from {@code QbConfig.Shooter} (G10: still the 16T CAD ratio until the CAD
 * approval; the 18T starting etas are in the tunables) [VERIFY CAD].
 */
public final class LaunchModel {
    /** The eta expansion points (m/s). */
    public static final double V_REF_MPS = 7.0;
    public static final double FEED_REF_MPS = 3.9;

    private final ShotParams params;
    private final double radiusPollenM;
    private final double radiusNectarM;
    /** Main-wheel radius, roller radius, roller turns per main turn. */
    public final double r1;
    public final double r2;
    public final double gRatio;

    /** The robot's geometry from {@code QbConfig.Shooter}. */
    public LaunchModel(ShotParams params, BallSpec pollen, BallSpec nectar) {
        this(params, pollen, nectar, 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M,
                0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M, QbConfig.Shooter.ROLLER_PER_MAIN_RATIO);
    }

    /** Explicit geometry (the 18T row of the S3 study, tests). */
    public LaunchModel(ShotParams params, BallSpec pollen, BallSpec nectar, double r1M, double r2M, double gRatio) {
        this.params = params;
        this.radiusPollenM = pollen.radiusM;
        this.radiusNectarM = nectar.radiusM;
        this.r1 = r1M;
        this.r2 = r2M;
        this.gRatio = gRatio;
    }

    private double radius(int piece) {
        return piece == ShotParams.NECTAR ? radiusNectarM : radiusPollenM;
    }

    /** eta_p at a surface speed and feed speed. */
    public double eta(int piece, double surfaceMps, double feedMps) {
        double dv = surfaceMps - V_REF_MPS;
        double df = feedMps - FEED_REF_MPS;
        return params.eta0(piece) + params.eta1(piece) * dv + params.eta2(piece) * df + params.eta3(piece) * dv * dv
                + params.eta4(piece) * dv * df;
    }

    /** Exit speed (m/s) at a main-shaft speed (rad/s) and feed speed. */
    public double exitSpeed(int piece, double wheelRadPerS, double feedMps) {
        double vm = wheelRadPerS * r1;
        return eta(piece, vm, feedMps) * vm;
    }

    /**
     * The main-shaft speed (rad/s) that gives a shooter-frame speed {@code shooterSpeedMps}: the positive root of
     * {@code (e0 + e1 (V_m - 7)) V_m = V_s} with {@code e0 = eta0 + eta2 (V_f - 3.9)}, {@code e1 = eta1 + eta4 (V_f - 3.9)},
     * then 2 Newton steps on the full form when eta3 is not 0. NaN when no positive root exists.
     */
    public double wheelFor(int piece, double shooterSpeedMps, double feedMps) {
        double df = feedMps - FEED_REF_MPS;
        double e0 = params.eta0(piece) + params.eta2(piece) * df;
        double e1 = params.eta1(piece) + params.eta4(piece) * df;
        double b = e0 - V_REF_MPS * e1;
        double vm;
        if (e1 == 0.0) {
            vm = shooterSpeedMps / b;
        } else {
            double disc = b * b + 4.0 * e1 * shooterSpeedMps;
            if (disc < 0.0) {
                return Double.NaN;
            }
            double q = b + Math.sqrt(disc);
            if (q == 0.0) {
                return Double.NaN;
            }
            vm = 2.0 * shooterSpeedMps / q; // the positive root, written so it never cancels
        }
        double e3 = params.eta3(piece);
        if (e3 != 0.0) {
            for (int i = 0; i < 2; i++) {
                double dv = vm - V_REF_MPS;
                double eta = e0 + e1 * dv + e3 * dv * dv;
                double f = eta * vm - shooterSpeedMps;
                double fp = eta + vm * (e1 + 2.0 * e3 * dv);
                if (fp == 0.0) {
                    break;
                }
                vm -= f / fp;
            }
        }
        if (!(vm > 0.0)) {
            return Double.NaN;
        }
        return vm / r1;
    }

    /** Backspin (rad/s) at a main-shaft speed: spinEta omega (r1 - G r2) / (2 r_b). */
    public double spinRadPerS(int piece, double wheelRadPerS) {
        return params.spinEta(piece) * wheelRadPerS * (r1 - gRatio * r2) / (2.0 * radius(piece));
    }

    /**
     * The surface's nominal spin ratio against the exit speed, {@code Sspin0 = spinEta (r1 - G r2) / (2 eta0 r1)}
     * (SHOT-PHYSICS.md 8.1); a change over 0.003 posts a rebuild.
     */
    public double spinRatio0(int piece) {
        return params.spinEta(piece) * (r1 - gRatio * r2) / (2.0 * params.eta0(piece) * r1);
    }

    /**
     * FRC 449's ideal (no-slip) launch with this geometry: returns the exit speed (m/s) for a ball {@code b} fed at
     * {@code feedMps} with no spin into wheels at {@code wheelRadPerS} with reflected inertia {@code iwKgM2}. Writes the
     * main-shaft speed after the ball to {@code out[0]} and the ball's spin (rad/s) to {@code out[1]} when there is room.
     */
    public double idealExit449(BallSpec b, double wheelRadPerS, double feedMps, double iwKgM2, double[] out) {
        return ideal449(b, wheelRadPerS, feedMps, 0.0, iwKgM2, r1, r2, gRatio, out);
    }

    /** {@link #idealExit449} with explicit geometry and the ball's spin in ({@code spinInRadPerS}, backspin positive). */
    public static double ideal449(BallSpec b, double wheelRadPerS, double feedMps, double spinInRadPerS, double iwKgM2,
                                  double r1M, double r2M, double gRatio, double[] out) {
        double rb = b.radiusM;
        double ib = b.inertiaKgM2();
        double a = r1M - gRatio * r2M;
        double c = r1M + gRatio * r2M;
        double wf = (4.0 * iwKgM2 * wheelRadPerS + 2.0 * a * (ib / rb) * spinInRadPerS + 2.0 * c * b.massKg * feedMps)
                / (4.0 * iwKgM2 + a * a * ib / (rb * rb) + c * c * b.massKg);
        if (out != null && out.length > 0) {
            out[0] = wf;
            if (out.length > 1) {
                out[1] = wf * a / (2.0 * rb);
            }
        }
        return wf * c / 2.0;
    }
}
