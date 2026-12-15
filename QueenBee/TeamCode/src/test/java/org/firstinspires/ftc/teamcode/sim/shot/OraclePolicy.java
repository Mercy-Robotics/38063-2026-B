package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;

/**
 * The perfect-knowledge policy that proves the rig (M4-PLAN.md 1.2, {@code ShotRigOracleTest}): it reads the rig's
 * truth (the robot's true pose and rates, the mechanisms' true angles and biases, this ball's drawn mass, size, Cd, and
 * clScale, the world's air and launch multipliers) and solves the shot with the truth's own launch and flight, noise
 * free. It cannot know the shot-to-shot noise or the gate jitter, which is what keeps it from a perfect score.
 * <p>
 * Solve: aim at the middle of the opening's usable height at its center column (the lip plus the ball's clearance up to
 * the roof minus its clearance), on the opening plane. For each hood angle (46 to 79 deg in 1.5 deg steps, once per
 * shot) a 2-D Newton on (main-shaft speed, turret angle) puts the truth flight through that point; the feasible hood
 * with the lowest wheel speed wins (the minimum-speed shot, where hood errors cost least, SHOT-PHYSICS.md 9.4). Each
 * later loop re-solves at that hood from the last answer (one or two Newton steps), at the predicted release time. It
 * commands the mechanisms so their true angles (sensor plus bias) land on the answer, and fires once the truth turret,
 * hood, and wheel predicted at release are within 0.15 deg, 0.15 deg, and 0.2%.
 * <p>
 * The internal flights use 2 ms steps (RK4 at 2 ms is within a small fraction of a millimeter of 0.5 ms over these
 * flights); the rig flies the real shot at 0.5 ms with contacts.
 */
public final class OraclePolicy implements ShotPolicy {
    private static final double SOLVE_STEP_S = 0.002;
    private static final double TURRET_TOL_RAD = StrictMath.toRadians(0.15);
    private static final double HOOD_TOL_RAD = StrictMath.toRadians(0.15);
    private static final double WHEEL_TOL_REL = 0.002;

    private final ShotRig rig;
    private final TruthLaunch tl;
    private final TruthFlight tf = new TruthFlight();
    private final TruthLaunch.Mech m = new TruthLaunch.Mech();
    private final double[] cross = new double[7];

    private boolean haveHood;
    /** Loops to wait before the next full hood search after one found nothing (the search is the costly part). */
    private int retryIn;
    private double hoodTrue;
    private double omega;
    private double psi;
    private boolean solved;
    private double tx;
    private double ty;
    private double tz;

    /** Counts for reports. */
    public int solves;
    public int failedSolves;

    public OraclePolicy(ShotRig rig) {
        this.rig = rig;
        this.tl = ShotRig.RobotModel.truthLaunch();
        tl.noise = false;
        tf.stepS = SOLVE_STEP_S;
    }

    @Override
    public String name() {
        return "oracle";
    }

    @Override
    public void reset(ShotRig.Known known) {
        haveHood = false;
        solved = false;
        retryIn = 0;
    }

    @Override
    public void decide(ShotRig.Known known, ShotInputs in, Decision out) {
        int piece = rig.ball.piece;
        double tau = rig.nominalTauS(piece);
        // the truth robot at the predicted release
        m.piece = piece;
        m.xM = rig.xM + rig.vxMps * tau;
        m.yM = rig.yM + rig.vyMps * tau;
        m.thetaRad = rig.thetaRad + rig.omegaRadPerS * tau;
        m.vxMps = rig.vxMps;
        m.vyMps = rig.vyMps;
        m.omegaRadPerS = rig.omegaRadPerS;
        m.liftM = rig.liftM;
        m.feedMps = ShotRig.RobotModel.feedMps(rig.liftM);
        aimPoint(rig.ball.radiusM());
        double turretFf = losRate(m) - m.omegaRadPerS;
        m.turretRateRadPerS = turretFf;
        if (!haveHood) {
            if (retryIn > 0) {
                retryIn--;
                out.feasible = false;
                out.reasonName = "NO_SOLUTION";
                return;
            }
            if (!chooseHood()) {
                retryIn = 25;
                out.feasible = false;
                out.reasonName = "NO_SOLUTION";
                failedSolves++;
                return;
            }
            haveHood = true;
        } else if (!solveAt(hoodTrue, omega, psi, 3)) {
            solved = false;
            haveHood = false;
            out.feasible = false;
            out.reasonName = "NO_SOLUTION";
            return;
        }
        solves++;
        out.feasible = true;
        out.turretRad = psi - rig.turretBiasRad;
        out.turretRateRadPerS = turretFf;
        out.hoodRad = hoodTrue - rig.hoodBiasRad;
        out.wheelRadPerS = omega;
        out.predX = tx;
        out.predY = ty;
        out.predZ = tz;
        // fire when the truth mechanisms predicted at release match the answer
        double turretAtRel = rig.turretSensorRad + rig.turretBiasRad + rig.turretRateRadPerS * tau;
        double hoodTrueNow = rig.hoodSensorRad + rig.hoodBiasRad;
        double dT = Math.abs(ShotRig.wrap(turretAtRel - psi));
        double dH = Math.abs(hoodTrueNow - hoodTrue);
        double dW = Math.abs(rig.wheelRadPerS - omega) / omega;
        boolean settled = Math.abs(rig.hoodRateRadPerS) < StrictMath.toRadians(2.0);
        out.fire = dT < TURRET_TOL_RAD && dH < HOOD_TOL_RAD && dW < WHEEL_TOL_REL && settled;
        if (!out.fire) {
            out.reasonName = dW >= WHEEL_TOL_REL ? "WHEEL_NOT_AT_SPEED"
                    : (dT >= TURRET_TOL_RAD ? "TURRET_OFF_TARGET" : "HOOD_OFF_TARGET");
        }
    }

    /** The aim point: the center column's usable middle, on the opening plane. */
    private void aimPoint(double rb) {
        CellContact.Cell c = rig.cell;
        double clear = rb + CellContact.RIM_RADIUS_M;
        double roofSlope = StrictMath.atan2(c.peakM - c.sideM, 0.5 * c.widthM);
        double top = c.peakM - clear / StrictMath.cos(roofSlope);
        double h = 0.5 * (clear + top);
        tx = c.lx + h * c.hx;
        ty = c.ly + h * c.hy;
        tz = c.lz + h * c.hz;
    }

    /** Line-of-sight rate to the aim point from the turret axis (SHOT-PHYSICS.md 9.3 step 5). */
    private double losRate(TruthLaunch.Mech s) {
        double ax = QbConfig.Turret.AXIS_X_M;
        double c = StrictMath.cos(s.thetaRad);
        double sn = StrictMath.sin(s.thetaRad);
        double px = s.xM + ax * c;
        double py = s.yM + ax * sn;
        double vx = s.vxMps - s.omegaRadPerS * (py - s.yM);
        double vy = s.vyMps + s.omegaRadPerS * (px - s.xM);
        double dx = tx - px;
        double dy = ty - py;
        double r2 = dx * dx + dy * dy;
        return (dy * vx - dx * vy) / r2;
    }

    private boolean chooseHood() {
        double low = QbConfig.Hood.SOFT_LOW_RAD;
        double high = QbConfig.Hood.SOFT_HIGH_RAD;
        double step = StrictMath.toRadians(1.5);
        double bestOmega = Double.MAX_VALUE;
        double bestHood = Double.NaN;
        double bestPsi = 0;
        double[] guess = new double[2];
        for (double h = low; h <= high + 1e-9; h += step) {
            initialGuess(h, guess);
            if (!solveAt(h, guess[0], guess[1], 12)) {
                continue;
            }
            if (!acceptable()) {
                continue;
            }
            if (omega < bestOmega) {
                bestOmega = omega;
                bestHood = h;
                bestPsi = psi;
            }
        }
        if (Double.isNaN(bestHood)) {
            return false;
        }
        hoodTrue = bestHood;
        return solveAt(bestHood, bestOmega, bestPsi, 6);
    }

    /** Descent window and arrival speed at the crossing (SHOT-PHYSICS.md 7.2 conditions 4 and 5). */
    private boolean acceptable() {
        double vx = cross[4];
        double vy = cross[5];
        double vz = cross[6];
        double vh = Math.sqrt(vx * vx + vy * vy);
        double descent = StrictMath.atan2(-vz, vh);
        double arrive = Math.sqrt(vh * vh + vz * vz);
        return descent >= StrictMath.toRadians(QbTuning.Shot.DESCENT_MIN_DEG)
                && descent <= StrictMath.toRadians(QbTuning.Shot.DESCENT_MAX_DEG)
                && arrive <= QbTuning.Shot.ARRIVE_MAX_MPS;
    }

    /** A no-drag first guess of the wheel speed and the turret angle for a hood angle. */
    private void initialGuess(double hood, double[] g) {
        ShotTruthWorld.RobotValues rv = rig.world.robot;
        double ax = QbConfig.Turret.AXIS_X_M;
        double px = m.xM + ax * StrictMath.cos(m.thetaRad);
        double py = m.yM + ax * StrictMath.sin(m.thetaRad);
        double dx = tx - px;
        double dy = ty - py;
        double r = Math.sqrt(dx * dx + dy * dy);
        double dz = tz - 0.43 - m.liftM;
        double ta = StrictMath.tan(hood);
        double den = 2.0 * StrictMath.cos(hood) * StrictMath.cos(hood) * (r * ta - dz);
        double v = den > 0 ? Math.sqrt(9.80665 * r * r / den) * 1.04 : 8.0;
        g[0] = v / (rv.eta0[rig.ball.piece] * rv.r1M);
        g[1] = ShotRig.wrap(StrictMath.atan2(dy, dx) - m.thetaRad - StrictMath.PI);
    }

    private final double[] res = new double[2];

    /** Newton on (omega, psi) at a hood angle; leaves the answer in omega, psi, cross. */
    private boolean solveAt(double hood, double w0, double p0, int maxIt) {
        double w = w0;
        double p = p0;
        for (int it = 0; it < maxIt; it++) {
            if (!residual(hood, w, p, res)) {
                return false;
            }
            double r0 = res[0];
            double r1 = res[1];
            if (Math.abs(r0) < 2e-4 && Math.abs(r1) < 2e-4) {
                omega = w;
                psi = p;
                residual(hood, w, p, res);
                return w > 0 && w < 0.95 * QbConfig.Shooter.MOTOR_FREE_RAD_PER_S
                        * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
            }
            double dw = 0.5;
            double dp = 1e-4;
            if (!residual(hood, w + dw, p, res)) {
                return false;
            }
            double a00 = (res[0] - r0) / dw;
            double a10 = (res[1] - r1) / dw;
            if (!residual(hood, w, p + dp, res)) {
                return false;
            }
            double a01 = (res[0] - r0) / dp;
            double a11 = (res[1] - r1) / dp;
            double det = a00 * a11 - a01 * a10;
            if (Math.abs(det) < 1e-18) {
                return false;
            }
            double sw = (a11 * r0 - a01 * r1) / det;
            double sp = (-a10 * r0 + a00 * r1) / det;
            w -= clampAbs(sw, 60.0);
            p -= clampAbs(sp, 0.3);
            if (w <= 1.0) {
                return false;
            }
        }
        return false;
    }

    private static double clampAbs(double v, double max) {
        return v > max ? max : (v < -max ? -max : v);
    }

    /** Lateral and vertical miss in the opening plane for a launch (noise free). */
    private boolean residual(double hood, double w, double p, double[] out) {
        m.hoodRad = hood;
        m.turretRad = p;
        m.wheelRadPerS = w;
        tl.launch(rig.world, rig.ball, m, tf);
        tf.stepS = SOLVE_STEP_S;
        CellContact.Cell c = rig.cell;
        if (!tf.flyToPlane(tx, ty, tz, c.nx, c.ny, c.nz, 2.0, cross)) {
            return false;
        }
        double dx = cross[0] - tx;
        double dy = cross[1] - ty;
        double dz = cross[2] - tz;
        out[0] = dx * c.wx + dy * c.wy + dz * c.wz;
        out[1] = dx * c.hx + dy * c.hy + dz * c.hz;
        // the crossing must be descending
        return cross[6] < 0.0;
    }
}
