package org.firstinspires.ftc.teamcode.sim.shot;

import java.util.EnumSet;
import java.util.Set;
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

    public enum Kind { NOMINAL, NOISE_OFF, DRAWN, MISMATCH, MODEL_ERROR, WIDE }

    /** What nobody has measured yet. A {@link Kind#WIDE} world draws these, each from everything that is plausible. */
    public enum Unknown {
        /** CELL bounce and friction. */
        BOUNCE,
        /** Exit speed over wheel speed, per piece. */
        EXIT,
        /** Launch angle against the hood's geometry, per piece. */
        ANGLE,
        /** The turret's zero. */
        YAW,
        /** The ball's speed into the wheels. */
        FEED,
        /** Gate command to release, per piece. */
        RELEASE,
        /** Shot-to-shot spread of speed and angle. */
        SCATTER,
        /** Air density and the ball's drag and lift; the ball itself belongs to the ball physics. */
        BALL
    }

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
    public static final double MASS_SPREAD_REL = 0.04;
    public static final double DIAMETER_SPREAD_M = 0.0015;
    /** Around the true mean [est]. */
    public static final double CD_SPREAD_REL = 0.05;
    /** Absolute [est]. */
    public static final double CL_SCALE_SPREAD = 0.10;
    /** Gecko on polyethylene [est]. */
    public static final double GRIP_MU_MEAN = 0.8;
    public static final double GRIP_MU_SPREAD = 0.1;
    /** [est] */
    public static final double SHELL_DENSITY_KG_M3 = 950.0;
    /**
     * CELL restitution [est, MEASURE on a real CELL]. Shots hold up to about 0.60 and fall off above it
     * ({@code ShotMismatchReportTest} prints the sweep).
     */
    public static final double COR_CELL = 0.30;
    public static final double MU_CELL = 0.35;
    public static final double COR_TILE = 0.60;
    public static final double MU_TILE = 0.50;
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
    public double sigmaExitRel = SIGMA_EXIT_REL;
    public double sigmaAngleRad = SIGMA_ANGLE_RAD;
    public double sigmaYawRad = SIGMA_YAW_RAD;
    public double feedScale = 1.0;
    /** Added to the nominal command-to-release time. */
    public final double[] releaseLateS = new double[2];
    public int shots;

    private final Rng worldRng;
    private final Rng ballRng;
    private final Rng shotRng;

    public ShotTruthWorld(Kind kind, long seed, RobotValues robot) {
        this(kind, seed, robot, EnumSet.allOf(Unknown.class));
    }

    /** The {@link Kind#WIDE} world of this seed with only {@code which} off nominal, at the values the full one has. */
    public static ShotTruthWorld wide(long seed, Set<Unknown> which) {
        return new ShotTruthWorld(Kind.WIDE, seed, RobotValues.fromRobot(), which);
    }

    private ShotTruthWorld(Kind kind, long seed, RobotValues robot, Set<Unknown> which) {
        this.kind = kind;
        this.seed = seed;
        // NOISE_OFF checks the robot's math; everywhere else tuning the robot must not move the truth
        this.robot = kind == Kind.NOISE_OFF ? robot : robot.withTruthGuesses();
        robot = this.robot;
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
            case WIDE:
                noise = true;
                perBall = true;
                drift = false;
                launchForm = LaunchForm.FRC449;
                drawUnknowns(which);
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

    /**
     * Every value is drawn whether it is used or not, so one unknown alone has the value it has among the others. Ranges:
     * research/14-ball-aerodynamics.md for the bounce (0.55 to 0.75 is the ball on hard plastic, and a CELL holding
     * balls absorbs more), friction, and air; the rest GUESS until the built shooter is filmed.
     */
    private void drawUnknowns(Set<Unknown> which) {
        double e = worldRng.uniform(0.20, 0.75);
        double mu = worldRng.uniform(0.15, 0.40);
        if (which.contains(Unknown.BOUNCE)) {
            corCell = e;
            muCell = mu;
        }
        for (int p = 0; p < 2; p++) {
            double exit = worldRng.uniform(-0.15, 0.15);
            double angle = StrictMath.toRadians(worldRng.uniform(-3.0, 3.0));
            double late = worldRng.uniform(-0.030, 0.030);
            double cd = worldRng.uniform(0.40, 0.60);
            double cl = worldRng.uniform(-0.05, 0.10);
            etaScale[p] += which.contains(Unknown.EXIT) ? exit : 0.0;
            dAlphaRad[p] += which.contains(Unknown.ANGLE) ? angle : 0.0;
            releaseLateS[p] = which.contains(Unknown.RELEASE) ? late : 0.0;
            if (which.contains(Unknown.BALL)) {
                cdMean[p] = cd;
                clScaleMean[p] = clScaleForCl(cl, p);
            }
        }
        double yaw = StrictMath.toRadians(worldRng.uniform(-2.0, 2.0));
        double feed = worldRng.uniform(0.70, 1.30);
        double scatter = worldRng.uniform(1.0, 3.0);
        double rho = worldRng.uniform(0.97, 1.03);
        dPsiRad += which.contains(Unknown.YAW) ? yaw : 0.0;
        feedScale = which.contains(Unknown.FEED) ? feed : 1.0;
        rhoKgM3 *= which.contains(Unknown.BALL) ? rho : 1.0;
        if (which.contains(Unknown.SCATTER)) {
            sigmaExitRel *= scatter;
            sigmaAngleRad *= scatter;
            sigmaYawRad *= scatter;
        }
    }

    public double feedMps(double liftM) {
        return feedScale * (liftM < 0.01 ? robot.feedDownMps : robot.feedRaisedMps);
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
        out.inertiaFactor = shellInertiaFactor(m, d);
        out.gripMu = mu;
        return out;
    }

    /** 0 with noise off. */
    public double shotGaussian(double sigma) {
        return noise ? shotRng.gaussian(sigma) : 0.0;
    }

    /**
     * Thick shell: {@code 0.4 (1 - q^5) / (1 - q^3)}, q = inner / outer radius, from the mass and the shell density.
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

    public static final class Ball {
        public int piece;
        public double massKg;
        public double diameterM;
        public double cd;
        public double clScale;
        public double spinDecayTauS;
        public double inertiaFactor;
        /** Against the wheels (the slip limit). */
        public double gripMu;

        public double radiusM() {
            return 0.5 * diameterM;
        }
    }

    /** What the solver and the gate believe, or the truth's own guesses in the same form. */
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

        /**
         * The same CAD with the truth's guesses for everything unmeasured. They equal the values the robot shipped with on
         * January 1, 2027, and stay when the robot is tuned.
         */
        public RobotValues withTruthGuesses() {
            RobotValues t = new RobotValues();
            double[][] guess = {{0.025, 0.043}, {0.50, 0.50}, {0.0, 0.0}, {0.0, 0.0}, {0.635, 0.641}, {0.758, 0.730},
                    {0.0, 0.0}, {0.012, 0.019}, {0.0, 0.0}, {0.0, 0.0}, {0.842, 0.811}, {0.0, 0.0}, diameterM};
            double[][] to = {t.massKg, t.cd, t.clScale, t.spinDecayTauS, t.inertiaFactor, t.eta0, t.eta1, t.eta2, t.eta3,
                    t.eta4, t.spinEta, t.dAlphaRad, t.diameterM};
            for (int i = 0; i < to.length; i++) {
                System.arraycopy(guess[i], 0, to[i], 0, 2);
            }
            t.rhoKgM3 = ShotRig.RobotModel.airDensity(0.0, 20.0);
            t.gMps2 = 9.80665;
            t.r1M = r1M;
            t.r2M = r2M;
            t.rollerPerMain = rollerPerMain;
            t.inertiaMainKgM2 = inertiaMainKgM2;
            t.feedDownMps = 3.0474743440721173;
            t.feedRaisedMps = 2.5189491614119133;
            return t;
        }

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
