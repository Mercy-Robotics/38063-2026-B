package org.firstinspires.ftc.teamcode.sim.shot;

import java.util.SplittableRandom;

/**
 * The shot sim's "true" world (TEST-PLAN.md 6.4, SHOT-PHYSICS.md 16.1; M4-PLAN.md 6): the values the balls really fly
 * with, drawn per seed, so the sim tests the robot's reduced model instead of agreeing with it.
 * <p>
 * Kinds:
 * <ul>
 *   <li>{@link Kind#NOMINAL}: true = the robot's values, shot-to-shot noise on, per-ball variation on (the solver's
 *   best case); the launch is the robot's reduced form (SHOT-PHYSICS.md 5.3) so "true = the solver's values" holds.</li>
 *   <li>{@link Kind#NOISE_OFF}: true = the robot's values, no noise, no per-ball variation (V1).</li>
 *   <li>{@link Kind#DRAWN}: every 6.4 value drawn per seed from its range (Cd 0.40 to 0.60, CL -0.05 to +0.10, eta
 *   x(1 +/- 3%), air x(1 +/- 3%), drift -1% per 20 shots); the launch is FRC 449 with slip.</li>
 *   <li>{@link Kind#MISMATCH}: every value at the far end of its range in the same (short) direction: Cd 0.60,
 *   CL -0.05, eta -3%, air +3%, mass +4%, drift on (the nightly {@code shots-mismatch}).</li>
 *   <li>{@link Kind#MODEL_ERROR}: V3 of SHOT-PHYSICS.md 16.2: Cd x1.2, clScale sign flipped (the shipped 0 flips to
 *   -1, the baseball fit's sign reversed), eta -3%, air density -10%.</li>
 * </ul>
 * Randomness: one {@link SplittableRandom} root per seed, split into a world stream (the true means, drawn once at
 * construction), a ball stream (each ball's mass, diameter, Cd, clScale, and grip, drawn <b>once</b> when the ball is
 * created, SIMULATORS.md 11.2 item 1), and a shot stream (shot-to-shot noise). Adding a draw to one stream never moves
 * another's numbers. Gaussians by Box-Muller with {@code StrictMath}.
 * <p>
 * Every [est] value below is a first guess until the team's measurements (docs/m4/SHOT-MEASURE.md) replace it.
 */
public final class ShotTruthWorld {
    public static final int POLLEN = 0;
    public static final int NECTAR = 1;

    public enum Kind { NOMINAL, NOISE_OFF, DRAWN, MISMATCH, MODEL_ERROR }

    /** How the truth launches a ball ({@link TruthLaunch}). */
    public enum LaunchForm {
        /** The robot's reduced eta model with the world's true coefficients (V1 and the nominal world). */
        REDUCED,
        /** FRC 449's dual-wheel model with the feed speed, inertia, the slip limit, and a per-piece slip factor. */
        FRC449
    }

    // ---- shot-to-shot noise (TEST-PLAN.md 6.4) [est] ----
    public static final double SIGMA_EXIT_REL = 0.010;
    public static final double SIGMA_ANGLE_RAD = StrictMath.toRadians(0.5);
    public static final double SIGMA_YAW_RAD = StrictMath.toRadians(0.5);
    public static final double SIGMA_SPIN_REL = 0.10;
    /** Gate timing jitter, s: the 50 Hz PWM frame phase plus the rest (SHOT-PHYSICS.md 5.6, 11.2: 8 ms) [est]. */
    public static final double SIGMA_TAU_S = 0.008;
    /** Release point scatter per axis, m [est]. */
    public static final double SIGMA_RELEASE_M = 0.002;
    // ---- per-ball variation [est until P1] ----
    public static final double MASS_SPREAD_REL = 0.04;
    public static final double DIAMETER_SPREAD_M = 0.0015;
    /** Per-ball Cd spread around the true mean (SHOT-PHYSICS.md 4.5: +/-5%) [est]. */
    public static final double CD_SPREAD_REL = 0.05;
    /** Per-ball clScale spread, absolute [est]. */
    public static final double CL_SCALE_SPREAD = 0.10;
    // ---- launch grip [est, VERIFY with P2] ----
    /** Gecko on polyethylene friction (SHOT-PHYSICS.md 5.7: about 0.8 [est]). */
    public static final double GRIP_MU_MEAN = 0.8;
    public static final double GRIP_MU_SPREAD = 0.1;
    /** Shell material density for the inertia factor (polyethylene about 950 kg/m^3, SHOT-PHYSICS.md 4.2) [est]. */
    public static final double SHELL_DENSITY_KG_M3 = 950.0;
    // ---- contact (appendix B, P2) [est, MEASURE] ----
    /**
     * CELL restitution [est, MEASURE P2b on a real CELL]. The capture is very sensitive to it: with the oracle on the
     * still grid (the 7.2 rule's arrivals of 2 to 4.8 m/s), e 0.30 keeps about 99% in the cup, e 0.40 about 68%, and
     * e 0.55 about 36% (the ball hits the cup back nearly square and comes straight out). 0.30 is the value at which
     * 7.2's ARRIVE_MAX of 5.5 m/s holds; a measured e above it means 7.2's arrival rule is wrong, not the solver
     * (docs/m4/handoffs-m4-sim.md). {@link ShotMismatchReportTest} reports the make rate across e.
     */
    public static final double COR_CELL = 0.30;
    public static final double MU_CELL = 0.35;
    public static final double COR_TILE = 0.60;
    public static final double MU_TILE = 0.50;
    public static final double COR_FLOWER = 0.50;
    public static final double MU_FLOWER = 0.30;
    /** Efficiency drift in the drawn and mismatch worlds: -1% per 20 shots (TEST-PLAN.md 6.4) [est]. */
    public static final double ETA_DRIFT_PER_SHOT = -0.01 / 20.0;

    /** What the robot believes (filled from the robot's shipped values, {@link RobotValues#fromRobot()}). */
    public final RobotValues robot;
    public final Kind kind;
    public LaunchForm launchForm;
    public final long seed;

    // ---- true means, per piece ----
    public final double[] cdMean = new double[2];
    public final double[] clScaleMean = new double[2];
    public final double[] massMeanKg = new double[2];
    public final double[] diameterMeanM = new double[2];
    public final double[] spinDecayTauS = new double[2];
    /** True launch efficiency relative to the robot's model: true = robot x (1 + etaScale). */
    public final double[] etaScale = new double[2];
    /** True launch-angle offset (the robot's dAlpha is its fit of this). */
    public final double[] dAlphaRad = new double[2];
    public double dPsiRad;
    public double rhoKgM3;
    public double gMps2;
    public boolean noise;
    public boolean perBall;
    public boolean drift;
    /** The CELL's restitution and friction in this world (the constants unless a report sweeps them). */
    public double corCell = COR_CELL;
    public double muCell = MU_CELL;
    /** Shots fired so far (for the drift). */
    public int shots;

    private final Rng worldRng;
    private final Rng ballRng;
    private final Rng shotRng;

    public ShotTruthWorld(Kind kind, long seed, RobotValues robot) {
        this.kind = kind;
        this.seed = seed;
        this.robot = robot;
        SplittableRandom root = new SplittableRandom(seed);
        this.worldRng = new Rng(root.split());
        this.ballRng = new Rng(root.split());
        this.shotRng = new Rng(root.split());
        for (int p = 0; p < 2; p++) {
            cdMean[p] = robot.cd[p];
            clScaleMean[p] = robot.clScale[p];
            massMeanKg[p] = robot.massKg[p];
            diameterMeanM[p] = robot.diameterM[p];
            spinDecayTauS[p] = robot.spinDecayTauS[p];
            etaScale[p] = 0.0;
            dAlphaRad[p] = robot.dAlphaRad[p];
        }
        dPsiRad = robot.dPsiRad;
        rhoKgM3 = robot.rhoKgM3;
        gMps2 = robot.gMps2;
        switch (kind) {
            case NOISE_OFF:
                noise = false;
                perBall = false;
                drift = false;
                launchForm = LaunchForm.REDUCED;
                break;
            case NOMINAL:
                noise = true;
                perBall = true;
                drift = false;
                launchForm = LaunchForm.REDUCED;
                break;
            case DRAWN:
                noise = true;
                perBall = true;
                drift = true;
                launchForm = LaunchForm.FRC449;
                for (int p = 0; p < 2; p++) {
                    cdMean[p] = worldRng.uniform(0.40, 0.60);
                    clScaleMean[p] = clScaleForCl(worldRng.uniform(-0.05, 0.10), p);
                    etaScale[p] = worldRng.uniform(-0.03, 0.03);
                }
                rhoKgM3 = robot.rhoKgM3 * (1.0 + worldRng.uniform(-0.03, 0.03));
                break;
            case MISMATCH:
                noise = true;
                perBall = true;
                drift = true;
                launchForm = LaunchForm.FRC449;
                for (int p = 0; p < 2; p++) {
                    cdMean[p] = 0.60;
                    clScaleMean[p] = clScaleForCl(-0.05, p);
                    etaScale[p] = -0.03;
                    massMeanKg[p] = robot.massKg[p] * 1.04;
                }
                rhoKgM3 = robot.rhoKgM3 * 1.03;
                break;
            case MODEL_ERROR:
            default:
                noise = true;
                perBall = true;
                drift = false;
                launchForm = LaunchForm.REDUCED;
                for (int p = 0; p < 2; p++) {
                    cdMean[p] = robot.cd[p] * 1.2;
                    clScaleMean[p] = robot.clScale[p] == 0.0 ? -1.0 : -robot.clScale[p];
                    etaScale[p] = -0.03;
                }
                rhoKgM3 = robot.rhoKgM3 * 0.90;
                break;
        }
    }

    /** The clScale that gives lift coefficient {@code cl} at the robot's nominal spin ratio (SHOT-PHYSICS.md 8.1). */
    public double clScaleForCl(double cl, int piece) {
        double f = TruthFlight.liftCurve(robot.nominalSpinRatio(piece));
        return f > 0.0 ? cl / f : 0.0;
    }

    /** The true launch-efficiency multiplier for the next shot, drift included. */
    public double etaMultiplier(int piece) {
        double m = 1.0 + etaScale[piece];
        if (drift) {
            m *= 1.0 + ETA_DRIFT_PER_SHOT * shots;
        }
        return m;
    }

    /** Creates a ball: its mass, diameter, Cd, clScale, and grip are drawn once, here (SIMULATORS.md 11.2 item 1). */
    public Ball newBall(int piece, Ball out) {
        double m = massMeanKg[piece];
        double d = diameterMeanM[piece];
        double cd = cdMean[piece];
        double cl = clScaleMean[piece];
        double mu = GRIP_MU_MEAN;
        if (perBall) {
            m *= 1.0 + ballRng.uniform(-MASS_SPREAD_REL, MASS_SPREAD_REL);
            d += ballRng.uniform(-DIAMETER_SPREAD_M, DIAMETER_SPREAD_M);
            cd *= 1.0 + ballRng.uniform(-CD_SPREAD_REL, CD_SPREAD_REL);
            cl += ballRng.uniform(-CL_SCALE_SPREAD, CL_SCALE_SPREAD) * (cl == 0.0 ? 0.0 : 1.0);
            mu += ballRng.uniform(-GRIP_MU_SPREAD, GRIP_MU_SPREAD);
        }
        out.piece = piece;
        out.massKg = m;
        out.diameterM = d;
        out.cd = cd;
        out.clScale = cl;
        out.spinDecayTauS = spinDecayTauS[piece];
        out.inertiaFactor = shellInertiaFactor(m, d);
        out.gripMu = mu;
        return out;
    }

    /** The shot-to-shot noise stream (gate jitter, release scatter, exit speed, angle, yaw, spin). */
    public Rng shotNoise() {
        return shotRng;
    }

    /** A normal draw from the shot stream, or 0 with noise off. */
    public double shotGaussian(double sigma) {
        return noise ? shotRng.gaussian(sigma) : 0.0;
    }

    /**
     * Thick-shell inertia factor {@code 0.4 (1 - q^5) / (1 - q^3)}, q = inner / outer radius, from the mass and the
     * shell density (SHOT-PHYSICS.md 4.2: about 0.635 POLLEN, 0.641 NECTAR).
     */
    public static double shellInertiaFactor(double massKg, double diameterM) {
        double r = 0.5 * diameterM;
        double r3 = r * r * r;
        double inner3 = r3 - 3.0 * massKg / (4.0 * StrictMath.PI * SHELL_DENSITY_KG_M3);
        if (inner3 <= 0.0) {
            return 0.4;
        }
        double q = StrictMath.cbrt(inner3) / r;
        double q3 = q * q * q;
        double q5 = q3 * q * q;
        return 0.4 * (1.0 - q5) / (1.0 - q3);
    }

    /** One ball, drawn once. */
    public static final class Ball {
        public int piece;
        public double massKg;
        public double diameterM;
        public double cd;
        public double clScale;
        public double spinDecayTauS;
        public double inertiaFactor;
        /** Friction of this ball against the wheels (the launch slip limit). */
        public double gripMu;

        public double radiusM() {
            return 0.5 * diameterM;
        }
    }

    /**
     * The robot's own shot values: what the solver and the gate believe. The sim never flies a ball with these unless
     * the world's kind says true = robot ({@link Kind#NOMINAL}, {@link Kind#NOISE_OFF}).
     */
    public static final class RobotValues {
        public final double[] massKg = new double[2];
        public final double[] diameterM = new double[2];
        public final double[] cd = new double[2];
        public final double[] clScale = new double[2];
        public final double[] spinDecayTauS = new double[2];
        public final double[] inertiaFactor = new double[2];
        public final double[] eta0 = new double[2];
        public final double[] eta1 = new double[2];
        public final double[] eta2 = new double[2];
        public final double[] eta3 = new double[2];
        public final double[] eta4 = new double[2];
        public final double[] spinEta = new double[2];
        public final double[] dAlphaRad = new double[2];
        public double dPsiRad;
        public double rhoKgM3;
        public double gMps2;
        /** Main wheel and top roller radii, roller-to-main ratio, main-shaft inertia. */
        public double r1M;
        public double r2M;
        public double rollerPerMain;
        public double inertiaMainKgM2;
        /** Kicker feed speed lift down and raised, m/s (SHOT-PHYSICS.md 5.1). */
        public double feedDownMps;
        public double feedRaisedMps;

        /** The nominal spin ratio against the exit speed, {@code spinEta (r1 - G r2) / (2 eta0 r1)} (8.1). */
        public double nominalSpinRatio(int piece) {
            return Math.abs(spinEta[piece] * (r1M - rollerPerMain * r2M) / (2.0 * eta0[piece] * r1M));
        }

        /** The robot's eta (SHOT-PHYSICS.md 5.3), with V_m = main-wheel surface speed and V_feed in m/s. */
        public double eta(int piece, double vmMps, double feedMps) {
            double dv = vmMps - 7.0;
            double df = feedMps - 3.9;
            return eta0[piece] + eta1[piece] * dv + eta2[piece] * df + eta3[piece] * dv * dv + eta4[piece] * dv * df;
        }

        /** The robot's shipped values (QbConfig and QbTuning.Shot, through {@link ShotRig.RobotModel}). */
        public static RobotValues fromRobot() {
            return ShotRig.RobotModel.robotValues();
        }
    }

    /** Seeded draws (SplittableRandom, Box-Muller with StrictMath). */
    public static final class Rng {
        private final SplittableRandom rng;
        private boolean haveSpare;
        private double spare;

        public Rng(SplittableRandom rng) {
            this.rng = rng;
        }

        public Rng(long seed) {
            this(new SplittableRandom(seed));
        }

        public double uniform() {
            return rng.nextDouble();
        }

        public double uniform(double lo, double hi) {
            return lo + (hi - lo) * rng.nextDouble();
        }

        public int nextInt(int bound) {
            return rng.nextInt(bound);
        }

        public double gaussian() {
            if (haveSpare) {
                haveSpare = false;
                return spare;
            }
            double u1 = rng.nextDouble();
            double u2 = rng.nextDouble();
            if (u1 < 1e-300) {
                u1 = 1e-300;
            }
            double r = StrictMath.sqrt(-2.0 * StrictMath.log(u1));
            double a = 2.0 * StrictMath.PI * u2;
            spare = r * StrictMath.sin(a);
            haveSpare = true;
            return r * StrictMath.cos(a);
        }

        public double gaussian(double sigma) {
            return sigma == 0.0 ? 0.0 : sigma * gaussian();
        }
    }
}
