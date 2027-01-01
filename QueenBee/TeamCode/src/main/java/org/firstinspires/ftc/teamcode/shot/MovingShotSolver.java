package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * The real-time shot solver. {@link #solve} finds the turret, hood, and wheel commands: it predicts the robot at the
 * release, then repeats a {@link CandidateSearch} until the release point settles (up to 3 passes). {@link #verify}
 * flies the result: run A flies the command and moves a small persistent nudge; run B flies the measured mechanisms
 * and alone feeds P(make), the arc, and the gate. An UNKNOWN piece is solved as both types, with one shared command.
 * <p>
 * SI, frame F. One instance per thread; allocation-free after construction, except when a surface fills
 * an empty slot.
 */
public final class MovingShotSolver {
    /** Surface slots. */
    public static final int SLOT_POLLEN = 0;
    public static final int SLOT_NECTAR = 1;
    public static final int SLOT_LOB = 2;

    /** The check's RK4 step (s). */
    public static final double CHECK_STEP_S = 0.005;
    private static final int MAX_PASSES = 3;
    /** Halvings between the two pieces' wheel speeds. */
    private static final int SHARE_STEPS = 8;

    private final ShotParams p;
    private final KickerFeed feed;
    private final ShotTrim trims;
    private final CameraRelativeAim cam;
    private final CandidateSearch search;
    /** The robot predicted at the release. */
    final ReleaseState release;
    final ShotCheck check;
    /** The checked arc of the measured mechanisms. */
    public final ShotArc arc;
    private final ShotSurface[] surfaces = new ShotSurface[3];
    private final ShotSurface[] pending = new ShotSurface[3];
    /** The aim used the camera's vector this loop. */
    public boolean usedCameraAim;
    public boolean crossCheckAgree = true;
    /** The target and pose are held for the feed window. */
    public boolean latched;
    public boolean liftAdviceRan;
    public boolean lastCold;
    public boolean lastUnknown;
    /** The release point's move in the last pass (m). */
    public double lastReleaseMoveM;

    private final double[] warmTheta = new double[3];
    private final boolean[] warmValid = new boolean[3];
    private final double[] lastPsiCmd = new double[3];
    private final double[] lastHoodCmd = new double[3];
    private boolean forceCold = true;
    private final ShotTarget lastTarget = new ShotTarget();
    private BallType lastPiece;
    private boolean haveLast;
    private double lastPoseX;
    private double lastPoseY;
    private double lastT = Double.NaN;
    private double psiDotFF;
    private final double[] scratch = new double[2];
    private double lastWheelCmd;
    private long loopCount;
    private boolean liftAdviceDue;
    private double liftAdviceScore;

    private boolean feedWindow;
    private final ShotTarget latchedTarget = new ShotTarget();
    private double latchX;
    private double latchY;
    private double latchTheta;
    private double latchOdoX;
    private double latchOdoY;
    private double latchOdoTheta;
    private double odoX;
    private double odoY;
    private double odoTheta;

    private final PieceSolve first = new PieceSolve();
    private final PieceSolve second = new PieceSolve();
    private final PieceSolve advice = new PieceSolve();
    private final ShotTarget shifted = new ShotTarget();
    private final Vec3 rel = new Vec3();
    private final Vec3 camD = new Vec3();
    private final ShotUncertainty unc;
    private boolean cameraAimNow;
    private double cosApproach;

    public MovingShotSolver(ShotParams params, ShotSurface pollen, ShotSurface nectar, ShotSurface lob,
                            LaunchModel launchModel, ShotUncertainty uncertainty, ShotTrim trim,
                            CameraRelativeAim cameraAim) {
        this.p = params;
        this.feed = new KickerFeed(params);
        this.trims = trim;
        this.cam = cameraAim;
        this.unc = uncertainty;
        ApertureCheck aperture = new ApertureCheck();
        this.search = new CandidateSearch(params, launchModel, trim, uncertainty, aperture);
        this.release = new ReleaseState(params);
        this.check = new ShotCheck(params, launchModel, trim, uncertainty, aperture, release);
        this.arc = check.arc;
        setSurface(SLOT_POLLEN, pollen);
        setSurface(SLOT_NECTAR, nectar);
        setSurface(SLOT_LOB, lob);
    }

    private void setSurface(int slot, ShotSurface s) {
        surfaces[slot] = s;
        if (s != null) {
            check.setSurface(slot, s);
        }
    }

    /** Takes effect at the start of the next loop, with a cold start. */
    public void swapSurface(int slot, ShotSurface s) {
        pending[slot] = s;
    }

    public ShotSurface surface(int slot) {
        return surfaces[slot];
    }

    /** True holds the target and the pose offset, so a late fix cannot move a shot that is under way. */
    public void setFeedWindow(boolean open) {
        feedWindow = open;
    }

    /** The checked height change per 1.0 of relative exit-speed change (m). */
    public double vertPerVRel() {
        return check.vertPerVRel;
    }

    /** The checked range (m). */
    public double verifyRangeM() {
        return check.rangeM;
    }

    public void reset() {
        for (int i = 0; i < 3; i++) {
            warmValid[i] = false;
            check.setNudge(i, 0.0, 0.0);
            lastPsiCmd[i] = 0.0;
            lastHoodCmd[i] = 0.0;
        }
        forceCold = true;
        haveLast = false;
        lastT = Double.NaN;
        psiDotFF = 0.0;
        lastWheelCmd = 0.0;
        loopCount = 0;
        liftAdviceDue = false;
        liftAdviceScore = 0.0;
        feedWindow = false;
        latched = false;
        odoX = 0.0;
        odoY = 0.0;
        odoTheta = 0.0;
        lastTarget.clear();
        lastPiece = null;
    }

    public void step(ShotInputs in, ShotSolution out) {
        solve(in, out);
        verify(in, out);
    }

    /** Fills the command part of {@code out}. */
    public void solve(ShotInputs in, ShotSolution out) {
        boolean swapped = applySwaps();
        out.clear();
        search.lookups = 0;
        liftAdviceRan = false;
        usedCameraAim = false;
        crossCheckAgree = true;
        check.clear();
        first.clear();
        second.clear();
        loopCount++;
        if (loopCount % Math.max(1, p.liftAdvicePeriod) == 0) {
            liftAdviceDue = true;
        }
        double dt = Double.isNaN(lastT) ? 0.0 : in.tNowS - lastT;
        trackOdometry(in, dt);
        lastT = in.tNowS;
        updateLatch(in);
        ShotTarget target = latched ? latchedTarget : in.target;

        BallType piece = in.piece == null ? BallType.UNKNOWN : in.piece;
        out.piece = piece;
        boolean lob = target.kind == ShotTarget.KIND_FLOWER_TOP;
        boolean unknown = piece == BallType.UNKNOWN && !lob;
        lastUnknown = unknown;
        int slot = lob ? SLOT_LOB : (piece.isNectar() ? SLOT_NECTAR : SLOT_POLLEN);
        int pieceIdx = slot == SLOT_POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
        boolean hasTarget = target.valid && target.kind != ShotTarget.KIND_NONE;
        if (!hasTarget || surfaces[slot] == null) {
            out.noShotBits = hasTarget ? NoShotReason.OUT_OF_SURFACE : NoShotReason.NO_TARGET;
            forceCold = true;
            return;
        }

        double x = in.xM;
        double y = in.yM;
        double th = in.thetaRad;
        if (latched) {
            x = latchX + (odoX - latchOdoX);
            y = latchY + (odoY - latchOdoY);
            th = latchTheta + (odoTheta - latchOdoTheta);
        }

        boolean cold = forceCold || swapped || !warmValid[slot] || !haveLast || !target.sameTargetAs(lastTarget)
                || piece != lastPiece || poseJumped(in, x, y, dt);
        if (cold) {
            check.setNudge(slot, 0.0, 0.0);
        }
        lastCold = cold;
        out.coldStart = cold;

        release.predict(in, x, y, th, pieceIdx);
        cameraAimNow = cam != null && !lob && cam.active(in);
        usedCameraAim = cameraAimNow;
        search.beginLoop(in, release.tauS, cameraAimNow);

        PieceSolve s = first;
        solvePiece(in, target, slot, pieceIdx, cold, MAX_PASSES, s, in.turretRad, in.hoodRad);
        if (unknown && surfaces[SLOT_NECTAR] != null) {
            // one warm pass from the first piece's elevation and release state
            if (s.feasible) {
                warmTheta[SLOT_NECTAR] = s.thetaG;
                solvePiece(in, target, SLOT_NECTAR, ShotParams.NECTAR, false, 1, second, s.psiC, s.hood);
            } else {
                solvePiece(in, target, SLOT_NECTAR, ShotParams.NECTAR, !warmValid[SLOT_NECTAR], 1, second,
                        in.turretRad, in.hoodRad);
            }
        }

        out.passes = s.passes;
        out.converged = s.converged;
        boolean feasible = s.feasible && s.converged;
        int bits = s.bits;
        if (s.feasible && !s.converged) {
            bits |= NoShotReason.NOT_CONVERGED;
        }
        double wheel = s.wheel * (1.0 + check.nudgeV[slot]);
        if (unknown) {
            if (second.feasible) {
                wheel = sharedWheel(s, s.wheel * (1.0 + check.nudgeV[SLOT_POLLEN]), second,
                        second.wheel * (1.0 + check.nudgeV[SLOT_NECTAR]));
            } else {
                feasible = false;
                bits |= second.bits;
            }
        }
        if (feasible && wheel > search.wheelMax()) {
            feasible = false;
            bits |= NoShotReason.WHEEL_LIMIT;
        }
        double psiCmd = s.psiC + check.nudgePsi[slot];
        if (s.feasible && Math.abs(psiCmd) > QbConfig.Turret.SOFT_LIMIT_RAD) {
            feasible = false;
            bits |= NoShotReason.TURRET_LIMIT;
        }
        if (lastWheelCmd > 0.0 && Math.abs(wheel - lastWheelCmd) < p.snapWheelRel * lastWheelCmd) {
            wheel = lastWheelCmd;
        }

        out.feasible = feasible;
        out.noShotBits = feasible ? 0 : (bits == 0 ? NoShotReason.OUT_OF_SURFACE : bits);
        out.thetaGRad = s.thetaG;
        if (s.feasible) {
            out.wheelRadPerS = wheel;
            out.hoodRad = p.snapHood(s.hood);
            out.turretRad = psiCmd;
            out.shooterSpeedMps = s.vs;
            lastWheelCmd = wheel;
            keepWarm(s);
            if (unknown && second.feasible) {
                keepWarm(second);
            }
        } else {
            // best effort: the turret along the bearing, the hood and wheel held
            out.turretRad = ShotMath.clampTurret(ShotMath.nearTurret(bearingPsi(s), in));
            out.hoodRad = lastHoodCmd[slot] != 0.0 ? lastHoodCmd[slot] : 0.5 * (QbConfig.Hood.SOFT_LOW_RAD
                    + QbConfig.Hood.SOFT_HIGH_RAD);
            out.wheelRadPerS = lastWheelCmd;
            warmValid[slot] = false;
        }
        forceCold = !s.feasible || s.edge;

        out.releaseX = s.px;
        out.releaseY = s.py;
        out.releaseZ = s.pz;
        out.releaseTimeS = in.tNowS + release.tauS;
        out.launchVx = s.usx + s.vLx;
        out.launchVy = s.usy + s.vLy;
        out.launchVz = s.usz + s.vLz;
        out.tofS = s.tof;
        out.descentRad = s.descent;
        out.arriveMps = s.arrive;
        out.sigmaLat = s.sigLat;
        out.sigmaVert = s.sigVert;
        out.nudgeV = check.nudgeV[slot];
        out.nudgePsi = check.nudgePsi[slot];
        psiDotFF = !s.feasible && s.rangeM == 0.0 ? 0.0 : release.turretFeedforward(s.px + s.dx, s.py + s.dy);
        out.turretRateRadPerS = psiDotFF;

        if (liftAdviceDue && !cold && !unknown && s.feasible && !lob) {
            liftAdvice(in, s);
            liftAdviceDue = false;
        }
        out.liftAdviceScore = liftAdviceScore;

        lastTarget.copyFrom(target);
        lastPiece = piece;
        lastPoseX = x;
        lastPoseY = y;
        haveLast = true;
        out.lookups = search.lookups;
    }

    /**
     * One wheel speed for either piece: the speed between their own two where both have the same P(make), with the hood
     * at {@code a}'s angle. The nearest edge alone does not say that: the opening narrows toward its peak.
     */
    private double sharedWheel(PieceSolve a, double wa, PieceSolve b, double wb) {
        PieceSolve slow = wa <= wb ? a : b;
        PieceSolve fast = slow == a ? b : a;
        double lo = Math.min(wa, wb);
        double hi = Math.max(wa, wb);
        double slowRise = slow.vertPerVRel(scratch) / lo;
        double fastRise = fast.vertPerVRel(scratch) / hi;
        if (!(slowRise > 0.0) || !(fastRise > 0.0)) {
            return 0.5 * (lo + hi);
        }
        // b flies at a's hood, which alone moves its crossing
        double hoodUp = StrictMath.cos(b.descent) * b.dzdth * (ReleaseGeometry.elevationRad(b.piece, a.hood)
                - ReleaseGeometry.elevationRad(b.piece, b.hood));
        double slowUp = slow == b ? hoodUp : 0.0;
        double fastUp = fast == b ? hoodUp : 0.0;
        double low = lo;
        double high = hi;
        for (int i = 0; i < SHARE_STEPS; i++) {
            double mid = 0.5 * (low + high);
            if (pMakeRaised(slow, slowUp + slowRise * (mid - lo)) > pMakeRaised(fast, fastUp + fastRise * (mid - hi))) {
                low = mid;
            } else {
                high = mid;
            }
        }
        return 0.5 * (low + high);
    }

    /** P(make) of the piece's solve with its crossing raised by {@code up} (m). */
    private double pMakeRaised(PieceSolve s, double up) {
        ApertureCheck.Result r = s.open;
        for (int i = 0; i < r.polyCount; i++) {
            r.polyV[i] -= up;
        }
        double pMake = unc.pMake(r, s.surface.ball().radiusM, s.sigLat, s.sigVert);
        for (int i = 0; i < r.polyCount; i++) {
            r.polyV[i] += up;
        }
        return pMake;
    }

    private boolean applySwaps() {
        boolean any = false;
        for (int i = 0; i < 3; i++) {
            if (pending[i] != null) {
                setSurface(i, pending[i]);
                pending[i] = null;
                warmValid[i] = false;
                any = true;
            }
        }
        return any;
    }

    private void trackOdometry(ShotInputs in, double dt) {
        if (dt > 0.0 && dt < 1.0 && in.velocityValid) {
            odoX += in.vxMps * dt;
            odoY += in.vyMps * dt;
            odoTheta += in.omegaRadPerS * dt;
        }
    }

    private void updateLatch(ShotInputs in) {
        if (feedWindow && !latched) {
            latchedTarget.copyFrom(in.target);
            latchX = in.xM;
            latchY = in.yM;
            latchTheta = in.thetaRad;
            latchOdoX = odoX;
            latchOdoY = odoY;
            latchOdoTheta = odoTheta;
        }
        latched = feedWindow;
    }

    private boolean poseJumped(ShotInputs in, double x, double y, double dt) {
        double ex = x - (lastPoseX + in.vxMps * dt);
        double ey = y - (lastPoseY + in.vyMps * dt);
        return ex * ex + ey * ey > p.poseJumpColdM * p.poseJumpColdM;
    }

    private void keepWarm(PieceSolve s) {
        lastPsiCmd[s.slot] = s.psiC;
        lastHoodCmd[s.slot] = s.hood;
        warmTheta[s.slot] = s.thetaG;
        warmValid[s.slot] = true;
    }

    /** Passes until the release point settles. A single pass starts from {@code psi0} and {@code hood0}. */
    private void solvePiece(ShotInputs in, ShotTarget t, int slot, int pieceIdx, boolean cold, int maxPasses,
                            PieceSolve s, double psi0, double hood0) {
        boolean raised = KickerFeed.raised(in.liftM);
        s.begin(slot, pieceIdx, surfaces[slot], raised, feed.speed(raised, in.feedFrac));
        double lift = in.liftKnown ? in.liftM : 0.0;
        cosApproach = StrictMath.cos(t.approachLimitRad);
        search.beginPiece(t, s, in.hoodFeedbackValid ? in.hoodRad : hood0);

        double psi = psi0;
        double hood = hood0;
        if (maxPasses > 1 && !cold) {
            psi = lastPsiCmd[slot];
            hood = lastHoodCmd[slot];
        }
        lastReleaseMoveM = Double.NaN;
        release.point(psi, hood, lift, pieceIdx, rel);
        while (s.passes < maxPasses && !s.converged) {
            s.passes++;
            if (!pass(in, t, s, cold)) {
                return;
            }
            release.point(s.psiC, s.hood, lift, pieceIdx, rel);
            double mx = rel.x - s.px;
            double my = rel.y - s.py;
            double mz = rel.z - s.pz;
            lastReleaseMoveM = Math.sqrt(mx * mx + my * my + mz * mz);
            // a single pass starts from a converged point
            s.converged = lastReleaseMoveM < p.releaseTolM || maxPasses == 1;
        }
        s.feasible = true;
    }

    /** One pass at release point {@code rel}; false when nothing is feasible from there. */
    private boolean pass(ShotInputs in, ShotTarget t, PieceSolve s, boolean cold) {
        s.px = rel.x;
        s.py = rel.y;
        s.pz = rel.z;
        s.vLx = release.launcherVx(rel.y, psiDotFF);
        s.vLy = release.launcherVy(rel.x, psiDotFF);
        s.vLz = 0.0;
        aimVector(in, t, s);
        s.rangeM = Math.sqrt(s.dx * s.dx + s.dy * s.dy);
        if (!(s.rangeM > 1e-6)) {
            s.bits |= NoShotReason.OUT_OF_RANGE_NEAR;
            return false;
        }
        s.cosPhi = s.dx / s.rangeM;
        s.sinPhi = s.dy / s.rangeM;

        // only a CELL's normal has a horizontal part
        double nh = Math.sqrt(t.normal.x * t.normal.x + t.normal.y * t.normal.y);
        if (nh > 1e-6) {
            double cosAng = -(s.cosPhi * t.normal.x + s.sinPhi * t.normal.y) / nh;
            if (cosAng <= 0.0) {
                s.bits |= NoShotReason.WRONG_SIDE;
                return false;
            }
            if (cosAng < cosApproach) {
                s.bits |= NoShotReason.OFF_AXIS;
                return false;
            }
        }
        int best = search.search(s, cold, warmTheta[s.slot], true);
        return best >= 0 && command(in, s, best);
    }

    /** The vector from the release point to the aim point, from the camera when it aims. */
    private void aimVector(ShotInputs in, ShotTarget t, PieceSolve s) {
        if (cameraAimNow && cam.aimVector(in, s.px, s.py, s.pz, camD)) {
            s.dx = camD.x;
            s.dy = camD.y;
            s.dz = camD.z;
            return;
        }
        if (cameraAimNow) {
            usedCameraAim = false; // the gate then sees the untrusted pose
        }
        s.dx = t.aim.x - s.px;
        s.dy = t.aim.y - s.py;
        s.dz = t.aim.z - s.pz;
        if (cam != null && !s.lob() && in.poseTrusted && cam.fresh(in)) {
            crossCheckAgree = cam.crossCheck(in, s.px, s.py, s.pz, t.aim.x, t.aim.y, t.aim.z);
            search.widen(cam.extraAzRad, cam.extraRangeM);
        }
    }

    /** Turns candidate {@code i} into the piece's turret, hood, and wheel. False past the turret's limits. */
    private boolean command(ShotInputs in, PieceSolve s, int i) {
        search.take(i, s);
        double alpha = StrictMath.asin(s.usz / s.vs);
        double az = StrictMath.atan2(s.usy, s.usx);
        s.hood = ReleaseGeometry.hoodForElevation(s.piece, alpha - p.dalphaRad(s.piece));
        double psiW = trims.commandAzimuth(az - release.theta - Math.PI - p.dpsiRad, s.piece, s.raised, s.rangeM);
        s.psiC = ShotMath.unwrapNear(psiW, in.turretValid ? in.turretRad : 0.0);
        if (Double.isNaN(s.psiC)) {
            s.bits |= NoShotReason.TURRET_LIMIT;
            s.psiC = ShotMath.clampTurret(ShotMath.nearTurret(psiW, in));
            return false;
        }
        search.fillSigmas(s);
        return true;
    }

    /** Scores the other lift state with one warm search. */
    private void liftAdvice(ShotInputs in, PieceSolve cur) {
        liftAdviceRan = true;
        boolean raised = !KickerFeed.raised(in.liftM);
        double rise = (raised ? QbConfig.Lift.SOFT_HIGH_M : QbConfig.Lift.SOFT_LOW_M) - (in.liftKnown ? in.liftM : 0.0);
        PieceSolve s = advice;
        s.begin(cur.slot, cur.piece, cur.surface, raised, feed.speed(raised, in.feedFrac));
        s.px = cur.px;
        s.py = cur.py;
        s.pz = cur.pz + rise;
        s.vLx = cur.vLx;
        s.vLy = cur.vLy;
        s.vLz = cur.vLz;
        s.dx = cur.dx;
        s.dy = cur.dy;
        s.dz = cur.dz - (s.pz - cur.pz);
        s.rangeM = cur.rangeM;
        s.cosPhi = cur.cosPhi;
        s.sinPhi = cur.sinPhi;
        int best = search.search(s, false, cur.thetaG, false);
        liftAdviceScore = best >= 0 ? search.score(best) - cur.score : Double.NEGATIVE_INFINITY;
    }

    private double bearingPsi(PieceSolve s) {
        if (!(s.rangeM > 0.0)) {
            return 0.0;
        }
        return ShotMath.wrap(StrictMath.atan2(s.sinPhi, s.cosPhi) - release.theta - Math.PI);
    }

    /** Fills the check part of {@code io}. */
    public void verify(ShotInputs in, ShotSolution io) {
        io.verified = first.feasible;
        if (first.feasible) {
            check.run(in, targetForCheck(in, first), first, lastUnknown, second, io);
        }
    }

    /** The target, moved so its aim point is the camera's when the camera aims. */
    private ShotTarget targetForCheck(ShotInputs in, PieceSolve s) {
        ShotTarget t = latched ? latchedTarget : in.target;
        if (!usedCameraAim) {
            return t;
        }
        ShotTarget w = shifted;
        w.copyFrom(t);
        double ox = (s.px + s.dx) - t.aim.x;
        double oy = (s.py + s.dy) - t.aim.y;
        double oz = (s.pz + s.dz) - t.aim.z;
        w.aim.set(t.aim.x + ox, t.aim.y + oy, t.aim.z + oz);
        w.origin.set(t.origin.x + ox, t.origin.y + oy, t.origin.z + oz);
        for (int k = 0; k < w.obstacleCount; k++) {
            w.obsAx[k] += ox;
            w.obsAy[k] += oy;
            w.obsAz[k] += oz;
            w.obsBx[k] += ox;
            w.obsBy[k] += oy;
            w.obsBz[k] += oz;
        }
        w.ringTopZM += oz;
        return w;
    }
}
