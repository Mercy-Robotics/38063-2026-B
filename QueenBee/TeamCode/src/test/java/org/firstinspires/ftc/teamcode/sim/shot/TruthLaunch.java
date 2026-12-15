package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ReleaseGeometry;

/**
 * The truth sim's launch (SHOT-PHYSICS.md 5.2, 5.7, 16.1; SIMULATORS.md 11.2 items 1 to 3; M4-PLAN.md 6).
 * <p>
 * <b>FRC 449's dual-wheel model</b> with the feed speed and the wheel inertia (no slip at the end of contact):
 * <pre>
 * omega_f = [4 Iw omega_i + 2 (r1 - G r2)(I_b / r_b) w_bi + 2 (r1 + G r2) m V_i]
 *           / [4 Iw + (r1 - G r2)^2 I_b / r_b^2 + (r1 + G r2)^2 m]
 * V_exit  = omega_f (r1 + G r2) / 2,      r_b w_b = omega_f (r1 - G r2) / 2   (positive = backspin)
 * </pre>
 * plus a <b>slip limit</b> (5.7): the tangential impulse the ball needs, {@code m (V_ideal - V_i)}, against what the
 * two wheels can give over the contact, {@code 2 mu N t_c}, with N from the ball's squish against the float springs
 * and {@code t_c = contactLength / mean speed}; a ball that needs more keeps only the share {@code s} of the gain.
 * Each ball's mass, diameter, and grip {@code mu} come from its own draw ({@link ShotTruthWorld.Ball}, drawn once per
 * ball). In the {@link ShotTruthWorld.LaunchForm#FRC449} form a per-piece slip factor (5.8: {@code eta0 = slip x the
 * ideal ratio}) is set once so that the nominal ball at the reference point (V_m 7 m/s, feed 3.9 m/s) leaves at the
 * robot's eta; everything else (the curvature in speed, the feed term, the mass, the grip) is the 449 physics. In the
 * {@link ShotTruthWorld.LaunchForm#REDUCED} form the truth uses the robot's reduced eta model with the world's true
 * multiplier (V1: "the reduced launch model as the truth's launch").
 * <p>
 * <b>Wheel drain per shot</b> (11.2 item 2): the 449 momentum exchange is the default; FRS's energy form (the ball's
 * gained energy {@code 1/2 m (V^2 - V_i^2) + 1/2 k m r_b^2 w_b^2} over an efficiency) and MoSim's load torque during
 * contact are computed beside it for V9. A fixed percent dip is never used.
 * <p>
 * <b>Launch velocity</b> (11.2 item 3): the exit point's true velocity on the moving chassis (robot velocity, robot turn
 * times the lever from the robot center, turret turn times the lever from the turret axis) plus the exit velocity; the
 * spin is backspin about the axis to the right of the shooter-frame launch direction plus the chassis and turret turn
 * about z_hat (6.1). Release point: the 5.5 formula from the main shaft and the hood (not the robot's CAD tables, so
 * V1 sees a release-geometry error), plus release scatter; gate timing jitter is drawn by the rig
 * ({@link ShotTruthWorld#SIGMA_TAU_S}).
 */
public final class TruthLaunch {
    /** Wheel drain forms (V9). */
    public enum Drain { MOMENTUM_449, ENERGY_FRS, LOAD_MOSIM }

    // ---- pinch [est, VERIFY with P2 and the shooter bench] ----
    /** Float spring preload, N (SHOT-PHYSICS.md 5.1: about 20 N on 2 springs). */
    public double springPreloadN = 20.0;
    /** Float spring rate, N/m (0.9 N/mm). */
    public double springRateNPerM = 900.0;
    /** Ball squish stiffness per piece, N/m [est 1.5 N/mm, MEASURE P2 B.1]. */
    public final double[] squishNPerM = {1500.0, 1500.0};
    /** Contact length in the pinch, m (5.7: about 8 ms from 3.9 to 8 m/s) [est]. */
    public double contactLengthM = 0.048;
    /** Main-wheel-side compression at release, m (5.5: c_p, est 3 mm) [MEASURE]. */
    public double releaseCompressionM = 0.003;
    /** Efficiency of the FRS energy form (the fed fixture's ball-gain over wheel-loss, about 0.70) [est]. */
    public double energyFormEfficiency = 0.70;
    /** Use the slip limit (false gives the plain 449 result, TruthLaunchTest). */
    public boolean slipLimit = true;
    /** Scale the FRC449 form to the robot's eta at the reference point (false: the plain 449 speeds, TruthLaunchTest). */
    public boolean matchRobotEta = true;
    /** Draw the shot-to-shot noise from the world (false: a noise-free launch that draws nothing, for the oracle). */
    public boolean noise = true;
    /** The drain the wheel really sees (the default is the 449 momentum exchange). */
    public Drain drain = Drain.MOMENTUM_449;

    // ---- geometry (robot frame B and turret frame, SHOT-PHYSICS.md 3 and 5.5) ----
    private final double turretAxisXM;
    private final double shaftUM;
    private final double shaftZM;

    // ---- results of the last launch ----
    public double exitMps;
    /** Backspin magnitude, rad/s. */
    public double backspinRadPerS;
    /** Share of the ideal speed gain the grip allowed (1 = no slip). */
    public double gripShare;
    /** Main-shaft speed after the ball, by the chosen drain. */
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
     * @param turretAxisXM turret axis x in the robot frame (QbConfig.Turret.AXIS_X_M)
     * @param shaftUM main shaft along the shot from the turret axis at lift 0 (minus QbConfig.Shooter.MAIN_SHAFT_X_M)
     * @param shaftZM main shaft height at lift 0 (QbConfig.Shooter.MAIN_SHAFT_Z_M)
     */
    public TruthLaunch(double turretAxisXM, double shaftUM, double shaftZM) {
        this.turretAxisXM = turretAxisXM;
        this.shaftUM = shaftUM;
        this.shaftZM = shaftZM;
    }

    /**
     * FRC 449's no-slip result: out[0] = omega_f (main shaft, rad/s), out[1] = V_exit (m/s), out[2] = w_b (rad/s,
     * positive = backspin).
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

    /** The normal force in the pinch (squish against the float springs), N. */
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

    /**
     * The share of the ideal speed gain the grip allows: {@code min(1, 2 mu N t_c / (m (V_ideal - V_i)))}.
     */
    public double gripShare(double mu, double normalN, double massKg, double vI, double vIdeal) {
        double need = massKg * (vIdeal - vI);
        if (need <= 0.0) {
            return 1.0;
        }
        double tc = contactLengthM / (0.5 * (vI + vIdeal));
        double avail = 2.0 * mu * normalN * tc;
        return avail >= need ? 1.0 : avail / need;
    }

    /** The truth mechanism and chassis state at release. */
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
        /** True main-shaft speed at feed, rad/s. */
        public double wheelRadPerS;
        public double feedMps;
    }

    /**
     * Launches {@code ball} from {@code m} into {@code flight} (state at release, clock reset). Draws the shot-to-shot
     * noise from the world's shot stream (exit speed, elevation, yaw, spin, release scatter). Fills the result fields.
     */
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

        // release point (5.5): S0 + (r1 + r_b - c_p) e_r(alpha) in the turret frame, then B, then F; alpha is the
        // CAD's geometric launch angle for this piece at this hood angle (the CAD is the robot; NECTAR leaves about
        // 0.7 deg under the hood angle)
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

        // shooter-frame launch vector, then the launcher's own velocity v_L (9.3 b, from the truth state)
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

        // spin: backspin about normalize(v_s_hat x z_hat), plus the turn rates about z (6.1)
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

    /** Pinch rest gap and float stop (QbConfig.Shooter), set by the rig. */
    public double restGapM = 0.061;
    public double floatMaxM = 0.027;

    /**
     * The FRC449 form's slip factor per piece: the robot's eta at the reference point (V_m 7 m/s, feed 3.9 m/s) over
     * the grip-limited 449 ratio of the nominal ball there (5.8: eta0 = slip x the ideal exit ratio).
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
            double k = ShotTruthWorld.shellInertiaFactor(m, d);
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

    /** The three drain forms; {@link #omegaAfter} takes the chosen one. */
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
