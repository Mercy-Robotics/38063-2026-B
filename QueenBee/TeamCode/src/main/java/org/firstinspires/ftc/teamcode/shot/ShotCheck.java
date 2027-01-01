package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/** Flies the solved shot each loop, and learns the small persistent nudge that cancels the solver's own bias. */
final class ShotCheck {
    private static final double RUN_MAX_TIME_S = 1.25;
    /**
     * Run B stands in for run A only on a still robot this near its commands, so the nudge never learns tracking
     * error.
     */
    private static final double SETTLED_RATE_RAD_PER_S = 0.01;
    private static final double SETTLED_TURRET_RAD = Math.toRadians(0.1);
    private static final double SETTLED_HOOD_RAD = Math.toRadians(0.2);
    private static final double SETTLED_WHEEL_REL = 0.005;
    private static final double NUDGE_DT_MAX_S = 0.1;

    /** The persistent nudge per surface slot: relative speed, and turret angle (rad). */
    final double[] nudgeV = new double[3];
    final double[] nudgePsi = new double[3];
    private double nudgeT = Double.NaN;

    /** Run B's arc and crossing (the first piece's for an UNKNOWN piece). */
    final ShotArc arc = new ShotArc();
    final Crossing crossing = new Crossing();
    /** P(make) per type for an UNKNOWN piece; NaN when not solved. */
    double pMakePollen = Double.NaN;
    double pMakeNectar = Double.NaN;
    /** Run B's vertical change at the target per unit relative exit speed (m), and its range (m). */
    double vertPerVRel = Double.NaN;
    double rangeM = Double.NaN;

    private final ShotParams p;
    private final LaunchModel launch;
    private final ShotTrim trims;
    private final ShotUncertainty unc;
    private final ApertureCheck aperture;
    private final ReleaseState release;
    private final FlightModel[] flight = new FlightModel[3];

    private final ApertureCheck.Result checkA = new ApertureCheck.Result();
    private final ApertureCheck.Result checkB = new ApertureCheck.Result();
    private final ApertureCheck.Result checkSecond = new ApertureCheck.Result();
    private final ShotArc arcSecond = new ShotArc();
    private final Crossing scratchCrossing = new Crossing();
    private final Vec3 rel = new Vec3();
    private final double[] sc = new double[2];

    ShotCheck(ShotParams p, LaunchModel launch, ShotTrim trims, ShotUncertainty unc, ApertureCheck aperture,
              ReleaseState release) {
        this.p = p;
        this.launch = launch;
        this.trims = trims;
        this.unc = unc;
        this.aperture = aperture;
        this.release = release;
    }

    void setSurface(int slot, ShotSurface s) {
        if (flight[slot] == null) {
            flight[slot] = new FlightModel(s.ball(), s.air(), MovingShotSolver.CHECK_STEP_S);
        } else {
            flight[slot].setBall(s.ball(), s.air());
        }
    }

    void setNudge(int slot, double vRel, double psiRad) {
        nudgeV[slot] = vRel;
        nudgePsi[slot] = psiRad;
    }

    void clear() {
        arc.clear();
        pMakePollen = Double.NaN;
        pMakeNectar = Double.NaN;
    }

    /**
     * Run A flies the command and moves the nudge; run B flies the measured mechanisms and fills {@code io}. With
     * {@code unknown}, {@code second} is the NECTAR solve and P(make) is the lower of the two.
     */
    void run(ShotInputs in, ShotTarget t, PieceSolve s, boolean unknown, PieceSolve second, ShotSolution io) {
        boolean still = release.still && settled(in, io);
        int steps = 0;
        if (!unknown && !still) {
            steps += runCommand(t, s);
            updateNudge(in, t, s, checkA, false, io);
        }
        steps += runMeasured(in, t, s, io.hoodRad, checkB, arc, crossing);
        if (!unknown && still) {
            updateNudge(in, t, s, checkB, true, io);
        }

        double pMake = pMake(checkB, s);
        if (unknown) {
            pMakePollen = pMake;
            if (second.feasible) {
                steps += runMeasured(in, t, second, io.hoodRad, checkSecond, arcSecond, scratchCrossing);
                pMakeNectar = pMake(checkSecond, second);
                pMake = Math.min(pMake, pMakeNectar);
            } else {
                pMake = 0.0;
            }
        }
        io.pMake = pMake;
        vertPerVRel = s.vertPerVRel(sc);
        rangeM = s.rangeM;
        io.crossX = crossing.x;
        io.crossY = crossing.y;
        io.crossZ = crossing.z;
        io.missM = checkB.missM;
        io.biasLatM = checkB.biasLatM;
        io.biasVertM = checkB.biasVertM;
        io.mLatPlus = checkB.mLatPlus;
        io.mLatMinus = checkB.mLatMinus;
        io.mVertPlus = checkB.mVertPlus;
        io.mVertMinus = checkB.mVertMinus;
        io.betaRad = checkB.betaRad;
        if (!checkB.pathClear) {
            io.noShotBits |= NoShotReason.BLOCKED;
        }
        io.nudgeV = nudgeV[s.slot];
        io.nudgePsi = nudgePsi[s.slot];
        io.rk4Steps = steps;
    }

    /** NaN fails every comparison, so a missing reading is not settled. */
    private boolean settled(ShotInputs in, ShotSolution cmd) {
        return Math.abs(in.turretRateRadPerS) < SETTLED_RATE_RAD_PER_S
                && in.turretValid && Math.abs(in.turretRad - cmd.turretRad) <= SETTLED_TURRET_RAD
                && in.hoodFeedbackValid && Math.abs(in.hoodRad - cmd.hoodRad) <= SETTLED_HOOD_RAD
                && in.wheelValid && cmd.wheelRadPerS > 0.0
                && Math.abs(in.wheelRadPerS - cmd.wheelRadPerS) <= SETTLED_WHEEL_REL * cmd.wheelRadPerS;
    }

    /** Run A: the command without the nudge. Returns the RK4 steps. */
    private int runCommand(ShotTarget t, PieceSolve s) {
        return fly(s, t, s.px, s.py, s.pz, s.vLx, s.vLy, s.psiC, p.snapHood(s.hood), s.wheel, checkA, null,
                scratchCrossing);
    }

    /**
     * Run B: the measured mechanisms pushed to the release. The hood servo stops at its command, so the push never goes
     * past it: the rate is one loop's difference, and its noise over a long release time would read as a miss.
     */
    private int runMeasured(ShotInputs in, ShotTarget t, PieceSolve s, double hoodCmd, ApertureCheck.Result out,
                            ShotArc arcOut, Crossing cOut) {
        double psi = ShotMath.clampTurret(in.turretRad + in.turretRateRadPerS * release.tauS);
        // Near its command the hood servo holds: the one-loop difference is sensor noise, and the lead would multiply it.
        double hoodRate = Math.abs(in.hoodRad - p.snapHood(s.hood)) <= p.hoodOnRad ? 0.0 : in.hoodRateRadPerS;
        double hood = in.hoodRad + hoodRate * release.tauS;
        hood = Math.max(Math.min(in.hoodRad, hoodCmd), Math.min(Math.max(in.hoodRad, hoodCmd), hood));
        hood = Math.max(QbConfig.Hood.STOP_LOW_RAD, Math.min(QbConfig.Hood.STOP_HIGH_RAD, hood));
        double wheel = !in.wheelValid ? 0.0
                : in.wheelAtReleaseRadPerS > 0.0 ? in.wheelAtReleaseRadPerS : in.wheelRadPerS;
        release.point(psi, hood, in.liftKnown ? in.liftM : 0.0, s.piece, rel);
        return fly(s, t, rel.x, rel.y, rel.z, release.launcherVx(rel.y, in.turretRateRadPerS),
                release.launcherVy(rel.x, in.turretRateRadPerS), psi, hood, wheel, out, arcOut, cOut);
    }

    /** Flies to the target plane and checks the crossing. A null arc skips the path check. */
    private int fly(PieceSolve s, ShotTarget t, double px, double py, double pz, double vLx, double vLy, double psi,
                    double hood, double wheel, ApertureCheck.Result out, ShotArc arcOut, Crossing cOut) {
        int piece = s.piece;
        double vExit = wheel > 0.0
                ? trims.trueSpeed(launch.exitSpeed(piece, wheel, s.feedMps), piece, s.raised, s.rangeM) : 0.0;
        double alpha = ReleaseGeometry.elevationRad(piece, hood) + p.dalphaRad(piece);
        double heading = trims.trueAzimuth(release.theta + Math.PI + psi + p.dpsiRad, piece, s.raised, s.rangeM);
        double ca = StrictMath.cos(alpha);
        double sa = StrictMath.sin(alpha);
        double ch = StrictMath.cos(heading);
        double sh = StrictMath.sin(heading);
        // backspin about the shooter's horizontal axis
        double spin = launch.spinRadPerS(piece, wheel);
        FlightModel f = flight[s.slot];
        f.setLaunch(px, py, pz, vExit * ca * ch + vLx, vExit * ca * sh + vLy, vExit * sa, spin * sh, -spin * ch, 0.0);
        f.runToPlane(t.kind == ShotTarget.KIND_FLOWER_TOP ? t.origin : t.aim, t.normal, RUN_MAX_TIME_S, cOut);
        if (arcOut != null) {
            arcOut.fill(f);
        }
        if (!cOut.found) {
            out.clear();
        } else if (arcOut != null) {
            aperture.evaluate(t, cOut, s.surface.ball().radiusM, arcOut.xyz, ShotArc.POINTS, out);
        } else {
            aperture.evaluate(t, cOut, s.surface.ball().radiusM, null, 0, out);
            out.pathClear = true;
            out.make = out.entering && out.inside && out.betaOk && out.descentOk && out.arriveOk;
        }
        return f.lastStepCount();
    }

    private double pMake(ApertureCheck.Result r, PieceSolve s) {
        return r.entering && r.descentOk && r.arriveOk && r.pathClear
                ? unc.pMake(r, s.surface.ball().radiusM, s.sigLat, s.sigVert) : 0.0;
    }

    /** Moves the persistent nudge toward canceling a run's bias: low pass, rate limit, clamp. */
    private void updateNudge(ShotInputs in, ShotTarget t, PieceSolve s, ApertureCheck.Result r, boolean flownWithNudge,
                             ShotSolution io) {
        io.biasLatA = r.biasLatM;
        io.biasVertA = r.biasVertM;
        if (!r.entering) {
            return;
        }
        int slot = s.slot;
        double baseV = flownWithNudge ? nudgeV[slot] : 0.0;
        double basePsi = flownWithNudge ? nudgePsi[slot] : 0.0;
        double perV = s.vertPerVRel(sc);
        double targetV = Math.abs(perV) > 1e-9 ? baseV - r.biasVertM / perV : nudgeV[slot];
        double targetPsi = s.rangeM > 1e-6 ? basePsi - biasLeft(t, s, r) / s.rangeM : nudgePsi[slot];
        double dt = in.tNowS - nudgeT;
        nudgeT = in.tNowS;
        if (!(dt > 0.0) || dt > NUDGE_DT_MAX_S) {
            dt = NUDGE_DT_MAX_S;
        }
        double k = dt / (p.nudgeTauS + dt);
        double dv = ShotMath.limit(k * (targetV - nudgeV[slot]), p.nudgeRateVRel);
        double dp = ShotMath.limit(k * (targetPsi - nudgePsi[slot]), p.nudgeRatePsiRad);
        nudgeV[slot] = ShotMath.limit(nudgeV[slot] + dv, p.nudgeMaxVRel);
        nudgePsi[slot] = ShotMath.limit(nudgePsi[slot] + dp, p.nudgeMaxPsiRad);
    }

    /** The lateral bias, + to the left of the shot. The width axis decides the sign; a FLOWER's is to the right. */
    private static double biasLeft(ShotTarget t, PieceSolve s, ApertureCheck.Result r) {
        double widthLeft = -s.sinPhi * t.widthAxis.x + s.cosPhi * t.widthAxis.y;
        return t.kind != ShotTarget.KIND_FLOWER_TOP && widthLeft >= 0.0 ? r.biasLatM : -r.biasLatM;
    }
}
