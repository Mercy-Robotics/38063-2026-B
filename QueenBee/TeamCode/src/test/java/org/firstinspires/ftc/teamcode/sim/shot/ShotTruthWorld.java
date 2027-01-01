package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.sim.SimTruth;

import java.util.Arrays;
import java.util.SplittableRandom;

/**
 * The values the balls really fly with, drawn per seed, so the sim tests the robot's model instead of agreeing with it.
 * <p> Each seed splits into a world stream (true means), a ball stream (drawn once per ball), and a shot stream
 * (shot-to-shot noise), so a new draw in one never moves another's numbers. Gaussians use Box-Muller with {@code
 * StrictMath}. [est] values wait for measurements.
 */
public final class ShotTruthWorld {
    public static final int POLLEN = 0;
    public static final int NECTAR = 1;

    public enum Kind { NOMINAL, NOISE_OFF, DRAWN, MISMATCH, MODEL_ERROR }

    /** How the truth launches a ball ({@link TruthLaunch}). */
    public enum LaunchForm {
        /** The robot's reduced eta model with the world's true coefficients. */
        REDUCED,
        /** The dual-wheel model with feed speed, inertia, a slip limit, and a per-piece slip factor. */
        FRC449
    }

    public static final double SIGMA_EXIT_REL = 0.010;
    public static final double SIGMA_ANGLE_RAD = StrictMath.toRadians(0.5);
    public static final double SIGMA_YAW_RAD = StrictMath.toRadians(0.5);
    public static final double SIGMA_SPIN_REL = 0.10;
    /** Gate timing jitter (s): the 50 Hz PWM frame phase plus the rest [est]. */
    public static final double SIGMA_TAU_S = 0.008;
    /** Per axis (m) [est]. */
    public static final double SIGMA_RELEASE_M = 0.002;
    /** Ball to ball within a match, GUESS. */
    public static final double MASS_SPREAD_REL = 0.02;
    public static final double DIAMETER_SPREAD_M = 0.0003;
    /** Around the true mean [est]. */
    public static final double CD_SPREAD_REL = 0.05;
    /** Absolute [est]. */
    public static final double CL_SCALE_SPREAD = 0.10;
    /** Gecko on polyethylene [est]. */
    public static final double GRIP_MU_MEAN = 0.8;
    public static final double GRIP_MU_SPREAD = 0.1;
    /**
     * CELL restitution [est, MEASURE on a real CELL]. The make rate is very sensitive to it: the oracle keeps about 99%
     * at 0.30, 68% at 0.40, and 36% at 0.55.
     */
    public static final double COR_CELL = 0.30;
    public static final double MU_CELL = 0.35;
    public static final double COR_TILE = SimTruth.TILE_COR[1];
    public static final double MU_TILE = SimTruth.TILE_MU[1];
    public static final double COR_FLOWER = 0.50;
    public static final double MU_FLOWER = 0.30;
    /** -1% per 20 shots [est]. */
    public static final double ETA_DRIFT_PER_SHOT = -0.01 / 20.0;

    public final RobotValues robot;
    public final Kind kind;
    public LaunchForm launchForm;
    public final long seed;

    public final double[] cdMean = new double[2];
    public final double[] clScaleMean = new double[2];
    public final double[] massMeanKg = new double[2];
    public final double[] diameterMeanM = new double[2];
    public final double[] spinDecayTauS = new double[2];
    /** True = robot x (1 + etaScale). */
    public final double[] etaScale = new double[2];
    public final double[] dAlphaRad = new double[2];
    public double dPsiRad;
    public double rhoKgM3;
    public double gMps2;
    public boolean noise;
    public boolean perBall;
    public boolean drift;
    public double corCell = COR_CELL;
    public double muCell = MU_CELL;
    public double corPlastic = SimTruth.PLASTIC_COR[1];
    public double muPlastic = SimTruth.PLASTIC_MU[1];
    public double muWall = SimTruth.WALL_MU[1];
    public double corTile = COR_TILE;
    public double muTile = MU_TILE;
    public double crrTile = SimTruth.TILE_CRR[1];
    public double kickShare = SimTruth.KICK_SHARE[1];
    public double climbRub = SimTruth.CLIMB_RUB[1];
    /** The lift caps for backspin and topspin; NaN = {@link #clScaleMean}, the robot's own law. */
    public double clBack = Double.NaN;
    public double clTop = Double.NaN;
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
            boolean same = kind == Kind.NOISE_OFF;                 // the robot's own model, to check the math
            massMeanKg[p] = same ? robot.massKg[p] : SimTruth.BALL_KG[p][1];
            diameterMeanM[p] = same ? robot.diameterM[p] : SimTruth.BALL_D_M[p][1];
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
                    String n = p == POLLEN ? "P" : "N";
                    cdMean[p] = draw("cd" + n, SimTruth.BALL_CD[p]);
                    massMeanKg[p] = draw("kg" + n, SimTruth.BALL_KG[p]);
                    diameterMeanM[p] = draw("d" + n, SimTruth.BALL_D_M[p]);
                    spinDecayTauS[p] = 1.0 / draw("spin" + n, SimTruth.SPIN_LOSS);
                    etaScale[p] = worldRng.uniform(-0.03, 0.03);
                }
                clBack = draw("clBack", SimTruth.LIFT_BACK);
                clTop = draw("clTop", SimTruth.LIFT_TOP);
                corPlastic = draw("corPlastic", SimTruth.PLASTIC_COR);
                corCell = Double.parseDouble(System.getProperty("ball.corCell", "" + corPlastic));
                muPlastic = draw("muPlastic", SimTruth.PLASTIC_MU);
                muCell = muPlastic;
                muWall = draw("muWall", SimTruth.WALL_MU);
                corTile = draw("corTile", SimTruth.TILE_COR);
                muTile = draw("muTile", SimTruth.TILE_MU);
                crrTile = draw("crrTile", SimTruth.TILE_CRR);
                kickShare = draw("kickShare", SimTruth.KICK_SHARE);
                climbRub = draw("climbRub", SimTruth.CLIMB_RUB);
                String kicker = System.getProperty("ball.kicker", "middle"); // nobody has measured it: best, middle, or worst
                if (!kicker.equals("middle")) {
                    int k = Arrays.asList("worst", "best").indexOf(kicker);
                    kickShare = SimTruth.KICK_SHARE[2 * k];
                    climbRub = SimTruth.CLIMB_RUB[2 - 2 * k];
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
                    massMeanKg[p] *= 1.04;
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

    double inertiaFactor(int piece) {
        return kind == Kind.NOISE_OFF ? robot.inertiaFactor[piece] : SimTruth.BALL_K[piece];
    }

    /** A value of this match, likeliest at {@code range[1]}; {@code -Dball.<name>=} fixes it for a study. */
    private double draw(String name, double[] range) {
        double u = worldRng.uniform();
        double lo = range[0];
        double hi = range[2];
        double at = (range[1] - lo) / (hi - lo);
        double v = u < at ? lo + StrictMath.sqrt(u * (hi - lo) * (range[1] - lo))
                : hi - StrictMath.sqrt((1.0 - u) * (hi - lo) * (hi - range[1]));
        return Double.parseDouble(System.getProperty("ball." + name, "" + v));
    }

    /** The clScale that gives lift coefficient {@code cl} at the robot's nominal spin ratio. */
    public double clScaleForCl(double cl, int piece) {
        double f = TruthFlight.liftCurve(robot.nominalSpinRatio(piece));
        return f > 0.0 ? cl / f : 0.0;
    }

    /** For the next shot, drift included. */
    public double etaMultiplier(int piece) {
        double m = 1.0 + etaScale[piece];
        if (drift) {
            m *= 1.0 + ETA_DRIFT_PER_SHOT * shots;
        }
        return m;
    }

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
        out.inertiaFactor = inertiaFactor(piece);
        out.clBack = clBack;
        out.clTop = clTop;
        out.gripMu = mu;
        return out;
    }

    /** 0 with noise off. */
    public double shotGaussian(double sigma) {
        return noise ? shotRng.gaussian(sigma) : 0.0;
    }

    public static final class Ball {
        public int piece;
        public double massKg;
        public double diameterM;
        public double cd;
        public double clScale;
        public double spinDecayTauS;
        public double inertiaFactor;
        public double clBack = Double.NaN;
        public double clTop = Double.NaN;
        /** Against the wheels (the slip limit). */
        public double gripMu;

        public double radiusM() {
            return 0.5 * diameterM;
        }
    }

    /** What the solver and the gate believe. */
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
        public double r1M;
        public double r2M;
        public double rollerPerMain;
        public double inertiaMainKgM2;
        /** Lift down and raised (m/s). */
        public double feedDownMps;
        public double feedRaisedMps;

        /** {@code spinEta (r1 - G r2) / (2 eta0 r1)}. */
        public double nominalSpinRatio(int piece) {
            return Math.abs(spinEta[piece] * (r1M - rollerPerMain * r2M) / (2.0 * eta0[piece] * r1M));
        }

        /** {@code vm} is the main-wheel surface speed (m/s). */
        public double eta(int piece, double vmMps, double feedMps) {
            double dv = vmMps - 7.0;
            double df = feedMps - 3.9;
            return eta0[piece] + eta1[piece] * dv + eta2[piece] * df + eta3[piece] * dv * dv + eta4[piece] * dv * df;
        }

        public static RobotValues fromRobot() {
            return ShotRig.RobotModel.robotValues();
        }
    }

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
