package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Wheel speed to ball speed and spin. Exit speed = eta(Vm, feed) Vm, with Vm the main wheel's surface speed and eta a
 * fitted efficiency per piece around {@link #V_REF_MPS} and {@link #FEED_REF_MPS}.
 */
public final class LaunchModel {
    public static final double V_REF_MPS = 7.0;
    public static final double FEED_REF_MPS = 3.9;

    private final ShotParams params;
    private final double radiusPollenM;
    private final double radiusNectarM;
    /** Main-wheel radius (m), roller radius (m), and roller turns per main turn. */
    public final double r1;
    public final double r2;
    public final double gRatio;

    public LaunchModel(ShotParams params, BallSpec pollen, BallSpec nectar) {
        this(params, pollen, nectar, 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M,
                0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M, QbConfig.Shooter.ROLLER_PER_MAIN_RATIO);
    }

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

    public double eta(int piece, double surfaceMps, double feedMps) {
        double dv = surfaceMps - V_REF_MPS;
        double df = feedMps - FEED_REF_MPS;
        return params.eta0(piece) + params.eta1(piece) * dv + params.eta2(piece) * df + params.eta3(piece) * dv * dv
                + params.eta4(piece) * dv * df;
    }

    public double exitSpeed(int piece, double wheelRadPerS, double feedMps) {
        double vm = wheelRadPerS * r1;
        return eta(piece, vm, feedMps) * vm;
    }

    /**
     * The main-shaft speed (rad/s) for a shooter-frame speed: the root of the quadratic in Vm, then two Newton steps
     * for the cubic eta3 term. NaN when there is none.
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

    /** Backspin at a main-shaft speed (rad/s). */
    public double spinRadPerS(int piece, double wheelRadPerS) {
        return params.spinEta(piece) * wheelRadPerS * (r1 - gRatio * r2) / (2.0 * radius(piece));
    }

    /** The nominal spin ratio: ball surface speed over exit speed. */
    public double spinRatio0(int piece) {
        return params.spinEta(piece) * (r1 - gRatio * r2) / (2.0 * params.eta0(piece) * r1);
    }
}
