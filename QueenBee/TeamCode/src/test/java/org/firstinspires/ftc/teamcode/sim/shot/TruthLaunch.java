package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;

/**
 * The truth sim's launch: FRC 449's dual-wheel no-slip model with the feed speed and wheel inertia, plus a slip limit
 * from the pinch force and the ball's grip. In the {@link ShotTruthWorld.LaunchForm#FRC449} form a per-piece slip
 * factor makes the nominal ball match the robot's eta at one reference point; in {@link
 * ShotTruthWorld.LaunchForm#REDUCED} the robot's own eta model is used with the world's true multiplier. <p> The
 * release point comes from the line-of-centers formula, not the robot's CAD tables, so the sim sees a release-geometry
 * error.
 */
public final class TruthLaunch {
    /** How much speed the wheel loses per ball: momentum exchange, energy over an efficiency, or load torque. */
    public enum Drain { MOMENTUM_449, ENERGY_FRS, LOAD_MOSIM }

    /** Float spring preload (N) [est, VERIFY]. */
    public double springPreloadN = 20.0;
    /** N/m [est, VERIFY]. */
    public double springRateNPerM = 900.0;
    /** Ball squish stiffness per piece (N/m) [est, MEASURE]. */
    public final double[] squishNPerM = {1500.0, 1500.0};
    /** In the pinch (m) [est]. */
    public double contactLengthM = 0.048;
    /** At the main wheel, at release (m) [est, MEASURE]. */
    public double releaseCompressionM = 0.003;
    /** The ball's gain over the wheel's loss [est]. */
    public double energyFormEfficiency = 0.70;
    /** False gives the plain no-slip result. */
    public boolean slipLimit = true;
    /** Scale the FRC449 form to the robot's eta at the reference point. */
    public boolean matchRobotEta = true;
    /** False draws nothing, for the oracle. */
    public boolean noise = true;
    public Drain drain = Drain.MOMENTUM_449;

    private final double turretAxisXM;
    private final double shaftUM;
    private final double shaftZM;

    public double exitMps;
    /** rad/s. */
    public double backspinRadPerS;
    /** The share of the ideal speed gain the grip allowed (1 = no slip). */
    public double gripShare;
    /** Main-shaft speed after the ball (rad/s), by the chosen drain. */
    public double omegaAfter;
    public double omegaAfter449;
    public double omegaAfterEnergy;
    public double omegaAfterMoSim;
    public double releaseXM;
    public double releaseYM;
    public double releaseZM;
    public double elevationRad;
    public double headingRad;

    private final double[] slipFactor = {Double.NaN, Double.NaN};
    private ShotTruthWorld slipWorld;
    private final double[] ideal = new double[3];

    /**
     * Lift down: {@code shaftUM} is the main shaft's distance along the shot from the turret axis, {@code shaftZM} its
     * height.
     */
    public TruthLaunch(double turretAxisXM, double shaftUM, double shaftZM) {
        this.turretAxisXM = turretAxisXM;
        this.shaftUM = shaftUM;
        this.shaftZM = shaftZM;
    }

    /**
     * The no-slip result: out[0] = main-shaft speed after (rad/s), out[1] = exit speed (m/s), out[2] = ball spin
     * (rad/s, positive = backspin).
     */
    public static void ideal449(double omegaI, double vI, double wbI, double massKg, double radiusM,
                                double inertiaFactor, double r1, double r2, double g, double iw, double[] out) {
        double sum = r1 + g * r2;
        double diff = r1 - g * r2;
        double ibOverRb = inertiaFactor * massKg * radiusM;        // I_b / r_b
        double ibOverRb2 = inertiaFactor * massKg;                 // I_b / r_b^2
        double num = 4.0 * iw * omegaI + 2.0 * diff * ibOverRb * wbI + 2.0 * sum * massKg * vI;
        double den = 4.0 * iw + diff * diff * ibOverRb2 + sum * sum * massKg;
        double omegaF = num / den;
        out[0] = omegaF;
        out[1] = omegaF * sum / 2.0;
        out[2] = omegaF * diff / (2.0 * radiusM);
    }

    /** Normal force in the pinch (N): the ball's squish against the float springs. */
    public double pinchNormalN(int piece, double diameterM, double restGapM, double floatMaxM) {
        double squeeze = diameterM - restGapM;
        if (squeeze <= 0.0) {
            return 0.0;
        }
        double kb = squishNPerM[piece];
        double free = kb * squeeze;
        if (free <= springPreloadN) {
            return free;                                           // the roller stays on its rest
        }
        double f = (free - springPreloadN) / (kb + springRateNPerM);
        if (f > floatMaxM) {
            f = floatMaxM;                                         // on the float stop: the ball takes the rest
            return kb * (squeeze - f);
        }
        return springPreloadN + springRateNPerM * f;
    }

    /** {@code min(1, 2 mu N t_c / (m (V_ideal - V_i)))}. */
    public double gripShare(double mu, double normalN, double massKg, double vI, double vIdeal) {
        double need = massKg * (vIdeal - vI);
        if (need <= 0.0) {
            return 1.0;
        }
        double tc = contactLengthM / (0.5 * (vI + vIdeal));
        double avail = 2.0 * mu * normalN * tc;
        return avail >= need ? 1.0 : avail / need;
    }

    public static final class Mech {
        public int piece;
        public double xM;
        public double yM;
        public double thetaRad;
        public double vxMps;
        public double vyMps;
        public double omegaRadPerS;
        public double turretRad;
        public double turretRateRadPerS;
        public double hoodRad;
        public double liftM;
        /** True main-shaft speed at feed (rad/s). */
        public double wheelRadPerS;
        public double feedMps;
    }

    /** Sets {@code flight} to the state at release, with shot-to-shot noise from the world's shot stream. */
    public void launch(ShotTruthWorld world, ShotTruthWorld.Ball ball, Mech m, TruthFlight flight) {
        ShotTruthWorld.RobotValues rv = world.robot;
        int p = ball.piece;
        double r1 = rv.r1M;
        double rb = ball.radiusM();
        double vm = m.wheelRadPerS * r1;
        double mult = world.etaMultiplier(p);
        double v;
        double wb;
        if (world.launchForm == ShotTruthWorld.LaunchForm.REDUCED) {
            v = mult * rv.eta(p, vm, m.feedMps) * vm;
            wb = rv.spinEta[p] * m.wheelRadPerS * (r1 - rv.rollerPerMain * rv.r2M) / (2.0 * rb);
            gripShare = 1.0;
            drains(ball, m.wheelRadPerS, m.feedMps, v, wb, rv);
        } else {
            double sf = matchRobotEta ? slipFactor(world, p) : 1.0;
            ideal449(m.wheelRadPerS, m.feedMps, 0.0, ball.massKg, rb, ball.inertiaFactor, r1, rv.r2M,
                    rv.rollerPerMain, rv.inertiaMainKgM2, ideal);
            double share = 1.0;
            if (slipLimit) {
                double n = pinchNormalN(p, ball.diameterM, restGapM, floatMaxM);
                share = gripShare(ball.gripMu, n, ball.massKg, m.feedMps, ideal[1]);
            }
            gripShare = share;
            double vGrip = m.feedMps + share * (ideal[1] - m.feedMps);
            v = mult * sf * vGrip;
            wb = sf * share * ideal[2];
            drains(ball, m.wheelRadPerS, m.feedMps, v, wb, rv);
        }
        v *= 1.0 + gauss(world, ShotTruthWorld.SIGMA_EXIT_REL);
        wb *= 1.0 + gauss(world, ShotTruthWorld.SIGMA_SPIN_REL);
        exitMps = v;
        backspinRadPerS = wb;

        // r1 + r_b - compression along the line of centers, in the turret frame, then the robot frame, then the field
        double alpha = ReleaseGeometry.elevationRad(p, m.hoodRad);
        double lever = r1 + rb - releaseCompressionM;
        double u = shaftUM - lever * StrictMath.sin(alpha);
        double z = shaftZM + lever * StrictMath.cos(alpha) + m.liftM;
        double cp = StrictMath.cos(m.turretRad);
        double sp = StrictMath.sin(m.turretRad);
        double xb = turretAxisXM - u * cp;
        double yb = -u * sp;
        double ct = StrictMath.cos(m.thetaRad);
        double st = StrictMath.sin(m.thetaRad);
        double px = m.xM + xb * ct - yb * st + gauss(world, ShotTruthWorld.SIGMA_RELEASE_M);
        double py = m.yM + xb * st + yb * ct + gauss(world, ShotTruthWorld.SIGMA_RELEASE_M);
        double pz = z + gauss(world, ShotTruthWorld.SIGMA_RELEASE_M);
        releaseXM = px;
        releaseYM = py;
        releaseZM = pz;

        // the launch vector relative to the launcher, then the launcher's own velocity
        double el = alpha + world.dAlphaRad[p] + gauss(world, ShotTruthWorld.SIGMA_ANGLE_RAD);
        double hd = m.thetaRad + StrictMath.PI + m.turretRad + world.dPsiRad
                + gauss(world, ShotTruthWorld.SIGMA_YAW_RAD);
        elevationRad = el;
        headingRad = hd;
        double ce = StrictMath.cos(el);
        double usx = v * ce * StrictMath.cos(hd);
        double usy = v * ce * StrictMath.sin(hd);
        double usz = v * StrictMath.sin(el);
        double tx = m.xM + turretAxisXM * ct;                      // turret axis in F
        double ty = m.yM + turretAxisXM * st;
        double vlx = m.vxMps - m.omegaRadPerS * (py - m.yM) - m.turretRateRadPerS * (py - ty);
        double vly = m.vyMps + m.omegaRadPerS * (px - m.xM) + m.turretRateRadPerS * (px - tx);

        // spin: backspin about the horizontal axis right of the shot, plus the turn rates about z
        double hx = StrictMath.cos(hd);
        double hy = StrictMath.sin(hd);
        double wx = wb * hy;
        double wy = -wb * hx;
        double wz = m.omegaRadPerS + m.turretRateRadPerS;
        flight.ball(ball, world.rhoKgM3, world.gMps2);
        flight.launch(px, py, pz, usx + vlx, usy + vly, usz, wx, wy, wz);
    }

    private double gauss(ShotTruthWorld world, double sigma) {
        return noise ? world.shotGaussian(sigma) : 0.0;
    }

    /** Set by the rig. */
    public double restGapM = 0.061;
    public double floatMaxM = 0.027;

    /**
     * The robot's eta at the reference point (V_m 7 m/s, feed 3.9 m/s) over the grip-limited ratio of the nominal ball
     * there.
     */
    public double slipFactor(ShotTruthWorld world, int piece) {
        if (slipWorld != world) {
            slipWorld = world;
            slipFactor[0] = Double.NaN;
            slipFactor[1] = Double.NaN;
        }
        if (Double.isNaN(slipFactor[piece])) {
            ShotTruthWorld.RobotValues rv = world.robot;
            double omega = 7.0 / rv.r1M;
            double m = rv.massKg[piece];
            double d = rv.diameterM[piece];
            double k = org.firstinspires.ftc.teamcode.sim.SimTruth.BALL_K[piece];
            double[] o = new double[3];
            ideal449(omega, 3.9, 0.0, m, 0.5 * d, k, rv.r1M, rv.r2M, rv.rollerPerMain, rv.inertiaMainKgM2, o);
            double share = 1.0;
            if (slipLimit) {
                share = gripShare(ShotTruthWorld.GRIP_MU_MEAN, pinchNormalN(piece, d, restGapM, floatMaxM), m,
                        3.9, o[1]);
            }
            double v449 = 3.9 + share * (o[1] - 3.9);
            slipFactor[piece] = rv.eta(piece, 7.0, 3.9) * 7.0 / v449;
        }
        return slipFactor[piece];
    }

    private void drains(ShotTruthWorld.Ball ball, double omegaI, double vI, double v, double wb,
                        ShotTruthWorld.RobotValues rv) {
        double r1 = rv.r1M;
        double sum = r1 + rv.rollerPerMain * rv.r2M;
        double diff = r1 - rv.rollerPerMain * rv.r2M;
        double m = ball.massKg;
        double rb = ball.radiusM();
        double ibOverRb = ball.inertiaFactor * m * rb;
        double iw = rv.inertiaMainKgM2;
        omegaAfter449 = omegaI - (2.0 * sum * m * (v - vI) + 2.0 * diff * ibOverRb * wb) / (4.0 * iw);
        double gain = 0.5 * m * (v * v - vI * vI) + 0.5 * ball.inertiaFactor * m * rb * rb * wb * wb;
        double e2 = omegaI * omegaI - 2.0 * gain / (energyFormEfficiency * iw);
        omegaAfterEnergy = e2 > 0.0 ? Math.sqrt(e2) : 0.0;
        omegaAfterMoSim = omegaI - m * (v - vI) * r1 / iw;
        switch (drain) {
            case ENERGY_FRS:
                omegaAfter = omegaAfterEnergy;
                break;
            case LOAD_MOSIM:
                omegaAfter = omegaAfterMoSim;
                break;
            case MOMENTUM_449:
            default:
                omegaAfter = omegaAfter449;
                break;
        }
    }
}
