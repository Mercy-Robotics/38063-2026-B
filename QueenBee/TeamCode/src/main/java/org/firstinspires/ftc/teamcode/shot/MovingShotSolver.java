package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * The real-time shot solver (SHOT-PHYSICS.md 9 and 10): the field-frame vector method on the shot surface, then the
 * per-loop check (runs A and B).
 * <p>
 * <b>Solve ({@link #solve}, 9.3 to 9.5, 9.7).</b>
 * <ol>
 *   <li>tau = the logged {@code readToWriteS} + {@code CMD_TO_RELEASE} of the piece + half a servo PWM frame (5.6).</li>
 *   <li>The robot at release: constant acceleration over tau (clamped to 1.25 x {@code SOTM_MAX_ACCEL_MPS2} and
 *       6 rad/s^2), the velocity over tau + {@code VEL_TAU_S}; inside the lead dead zone (S4) the velocity and turn are
 *       taken as 0. Inside the feed window the target and the pose offset are latched (S4, S10).</li>
 *   <li>Up to 3 passes on the release point (stop under {@code RELEASE_TOL_M}): the release point from the turret and hood
 *       of the last pass; the launcher velocity {@code v_L = v_r + omega_r z x (P - r_r) + psiDot z x (P - T_r)};
 *       {@code D = C - P} (or the camera's vector, 11.4); the range and side checks; the candidates (7 warm around the
 *       last elevation, 16 cold from 15 to 85 deg) plus 2 golden-section steps, each
 *       {@code u_s = u_g - v_L} with {@code u_g} from the surface, scored by
 *       {@code min(mLat / sigmaLat, mVert / sigmaVert)} (9.4).</li>
 *   <li>Hysteresis ({@code HYSTERESIS_SCORE} 0.10), the run-A nudge, and the snaps (hood 0.2 deg, wheel 0.2%).</li>
 *   <li>The turret feedforward from the turret point's line-of-sight rate (S7).</li>
 * </ol>
 * Trims are applied exactly once ({@link ShotTrim}): the command divides and subtracts, the check multiplies and adds.
 * <p>
 * <b>Check ({@link #verify}, 9.6).</b> Run A flies the command (without the nudge) and moves the persistent nudge (low
 * pass {@code NUDGE_TAU_S}, rate-limited, clamped to +/-1.5% and +/-0.5 deg); it is skipped when the robot is still and
 * settled, every mechanism on its command (its bias then comes from run B, which flies the same state), and on the
 * UNKNOWN path. Run B flies the measured mechanisms pushed to the
 * release and alone feeds P(make), the arc, and the gate.
 * <p>
 * <b>UNKNOWN head (9.9):</b> POLLEN is solved in full, NECTAR by one warm pass from POLLEN's elevation; the command takes
 * the mean wheel speed; each piece gets one run B; run A and lift advice are skipped. <b>Lift advice (9.8):</b> every
 * {@code LIFT_ADVICE_PERIOD}-th loop one warm, surface-only pass for the other lift state; moved to the next loop on a
 * cold or UNKNOWN loop. <b>Surfaces</b> change only at a loop boundary ({@link #swapSurface}).
 * <p>
 * Counts for {@code ShotOpCountTest}: surface lookups, RK4 steps, derivative calls, transcendental calls in the solve and
 * geometry (the candidate scoring uses a fixed polynomial sine and cosine, so it makes none), and the P(make) integrals.
 * One instance per thread. Pure Java, SI, field frame, {@code StrictMath}; allocation-free after construction.
 */
public final class MovingShotSolver {
    /** Surface slots. */
    public static final int SLOT_POLLEN = 0;
    public static final int SLOT_NECTAR = 1;
    public static final int SLOT_LOB = 2;
    /** The longest flight the solver accepts (s): the check's 250 steps at 5 ms cover 1.25 s. */
    public static final double TOF_MAX_S = 1.2;
    /** The check's RK4 step (s, SHOT-PHYSICS.md 6.2: 5 ms, at most 250 steps a run). */
    public static final double CHECK_STEP_S = 0.005;
    /** The check's flight cap (s). */
    static final double RUN_MAX_TIME_S = 1.25;
    /** The yaw acceleration clamp of the release prediction (rad/s^2, 9.3 step 2). */
    static final double ALPHA_CLAMP_RAD_PER_S2 = 6.0;
    /** The acceleration clamp's factor on {@code SOTM_MAX_ACCEL_MPS2} (9.3 step 2). */
    static final double ACCEL_CLAMP_FACTOR = 1.25;
    /** The cold candidates span (rad): 15 to 85 deg (9.3 step e). */
    static final double COLD_LO_RAD = Math.toRadians(15.0);
    static final double COLD_HI_RAD = Math.toRadians(85.0);
    /** Rates under these count as settled for skipping run A (rad/s). */
    static final double SETTLED_RATE_RAD_PER_S = 0.01;
    /**
     * How near its command each mechanism must be for run B to stand in for run A on a still robot (9.6) [est]: well
     * inside the gate's on-target bands, so the nudge never learns tracking error (the turret 0.1 deg, the hood one snap
     * step, the wheel 0.5%, about the observer's noise).
     */
    static final double SETTLED_TURRET_RAD = Math.toRadians(0.1);
    static final double SETTLED_HOOD_RAD = Math.toRadians(0.2);
    static final double SETTLED_WHEEL_REL = 0.005;
    /** The golden ratio's small part. */
    static final double GOLD = 0.3819660112501051;
    static final int MAX_CAND = 24;
    static final int MAX_PASSES = 3;
    /** The longest loop gap the nudge low pass uses (s). */
    static final double NUDGE_DT_MAX_S = 0.1;

    /** One piece's solve. */
    static final class PieceSol {
        boolean feasible;
        int bits;
        int slot;
        int piece;
        boolean converged;
        int passes;
        // the release state of the last pass
        double px;
        double py;
        double pz;
        double vLx;
        double vLy;
        double vLz;
        double dx;
        double dy;
        double dz;
        double rangeM;
        double cosPhi;
        double sinPhi;
        // the chosen candidate
        double thetaG;
        double score;
        double vs;
        double usx;
        double usy;
        double usz;
        double vg;
        double tof;
        double descent;
        double arrive;
        double dzdv;
        double dzdth;
        double wheel;
        double psiC;
        double hood;
        double sigLat;
        double sigVert;
        boolean edge;

        void clear() {
            feasible = false;
            bits = 0;
            converged = false;
            passes = 0;
            thetaG = 0.0;
            score = Double.NEGATIVE_INFINITY;
            wheel = 0.0;
            psiC = 0.0;
            hood = 0.0;
            edge = false;
        }
    }

    // ---- collaborators
    private final ShotParams p;
    private final LaunchModel launch;
    private final KickerFeed feed;
    private final ShotUncertainty unc;
    private final ShotTrim trims;
    private final CameraRelativeAim cam;
    private final ApertureCheck aperture;
    private final ShotSurface[] surfaces = new ShotSurface[3];
    private final ShotSurface[] pending = new ShotSurface[3];
    private final FlightModel[] flight = new FlightModel[3];

    // ---- outputs beyond ShotSolution
    /** Run B's arc (the first piece on the UNKNOWN path) and the second piece's arc. */
    public final ShotArc arc = new ShotArc();
    public final ShotArc arcSecond = new ShotArc();
    /** Run B's and run A's check results (first piece), and the second piece's run B. */
    public final ApertureCheck.Result checkB = new ApertureCheck.Result();
    public final ApertureCheck.Result checkA = new ApertureCheck.Result();
    public final ApertureCheck.Result checkB2 = new ApertureCheck.Result();
    /** Run B's crossing. */
    public final Crossing crossing = new Crossing();
    /** P(make) per piece on the UNKNOWN path (NaN when not solved). */
    public double pMakePollen = Double.NaN;
    public double pMakeNectar = Double.NaN;
    /**
     * Run B's vertical crossing change per unit relative exit speed (m; {@code dzdv cos(descent) vg}, the nudge's
     * denominator), and its range (m): what {@code ShotTrim.addRecord} needs with a measured shot (NaN until a verified
     * loop). M4 INTEGRATE: the SOLVE handoff's "carry run B's dzdvS", kept here so the logged solution keeps its layout.
     */
    public double vertPerVRel = Double.NaN;
    public double verifyRangeM = Double.NaN;
    /** Camera-relative aim was used this loop; the live cross-check agreed. */
    public boolean usedCameraAim;
    public boolean crossCheckAgree = true;
    /** The feed-window latches held this loop (logged). */
    public boolean latchTarget;
    public boolean latchPose;
    /** The lead dead zone was active this loop. */
    public boolean leadDeadZone;
    /** Lift advice ran this loop; the current lift state's best score at the last advice. */
    public boolean liftAdviceRan;
    public double liftAdviceCurrentScore;
    /** tau of this loop (s). */
    public double tauS;
    /** The predicted robot at release (frame F). */
    public double relRobotX;
    public double relRobotY;
    public double relRobotTheta;
    public double relVx;
    public double relVy;
    public double relOmega;
    /** The 3-pass stop: the release point's last move (m). */
    public double lastReleaseMoveM;

    // ---- op counts of the last loop
    public int lastLookups;
    public int lastRk4Steps;
    public long lastDerivCalls;
    public int lastTranscendental;
    public int lastIntegrals;
    public int lastIntegralTranscendental;
    public boolean lastCold;
    public boolean lastUnknown;

    // ---- loop-to-loop state
    private final double[] warmTheta = new double[3];
    private final boolean[] warmValid = new boolean[3];
    private final double[] lastPsiCmd = new double[3];
    private final double[] lastHoodCmd = new double[3];
    private final double[] nudgeV = new double[3];
    private final double[] nudgePsi = new double[3];
    private boolean forceCold = true;
    private final ShotTarget lastTarget = new ShotTarget();
    private BallType lastPiece;
    private boolean haveLast;
    private double lastPoseX;
    private double lastPoseY;
    private double lastT = Double.NaN;
    private double psiDotFF;
    private double lastWheelCmd;
    private long loopCount;
    private boolean liftAdviceDue;
    private double liftAdviceScore;
    // feed-window latch
    private boolean feedWindow;
    private boolean latched;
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

    // ---- scratch
    private final PieceSol first = new PieceSol();
    private final PieceSol second = new PieceSol();
    private final PieceSol advice = new PieceSol();
    private final SurfaceSample cursor = new SurfaceSample();
    private final ShotUncertainty.Budget budget = new ShotUncertainty.Budget();
    private final ApertureCheck.Result scoreRes = new ApertureCheck.Result();
    private final ShotTarget work = new ShotTarget();
    private final Vec3 rel = new Vec3();
    private final Vec3 tmp = new Vec3();
    private final Vec3 camD = new Vec3();
    private final double[] cTheta = new double[MAX_CAND];
    private final double[] cScore = new double[MAX_CAND];
    private final boolean[] cOk = new boolean[MAX_CAND];
    private final double[] cVs = new double[MAX_CAND];
    private final double[] cHoodSin = new double[MAX_CAND];
    private final int[] cBits = new int[MAX_CAND];
    private final double[] sc = new double[2];
    private int trans;
    private long lookupBase;
    private double sinHoodLo;
    private double sinHoodHi;
    private double sinBetaMin;
    private double cosApproach;
    private double measuredHoodSin;
    private boolean cameraAimNow;
    private double extraAz;
    private double extraRange;
    /** cos and sin of the predicted heading at release (set in {@link #predict}). */
    private double cosThR = 1.0;
    private double sinThR;
    private final double[] cVg = new double[MAX_CAND];
    private final double[] cTof = new double[MAX_CAND];
    private final double[] cDesc = new double[MAX_CAND];
    private final double[] cArr = new double[MAX_CAND];
    private final double[] cDzdv = new double[MAX_CAND];
    private final double[] cDzdth = new double[MAX_CAND];

    public MovingShotSolver(ShotParams params, ShotSurface pollen, ShotSurface nectar, ShotSurface lob,
                            LaunchModel launchModel, ShotUncertainty uncertainty, ShotTrim trim,
                            CameraRelativeAim cameraAim) {
        this.p = params;
        this.launch = launchModel;
        this.feed = new KickerFeed(params);
        this.unc = uncertainty;
        this.trims = trim;
        this.cam = cameraAim;
        this.aperture = new ApertureCheck(uncertainty);
        surfaces[SLOT_POLLEN] = pollen;
        surfaces[SLOT_NECTAR] = nectar;
        surfaces[SLOT_LOB] = lob;
        for (int i = 0; i < 3; i++) {
            if (surfaces[i] != null) {
                flight[i] = new FlightModel(surfaces[i].ball(), surfaces[i].air(), CHECK_STEP_S,
                        FlightModel.DEFAULT_MAX_STEPS);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------- control

    /** Posts a new surface for a slot; it takes effect at the start of the next loop (a loop boundary) with a cold start. */
    public void swapSurface(int slot, ShotSurface s) {
        if (slot >= 0 && slot < 3) {
            pending[slot] = s;
        }
    }

    /** The surface a slot uses now. */
    public ShotSurface surface(int slot) {
        return surfaces[slot];
    }

    /**
     * The feed window (9.3): {@code FireMachine} opens it at FEED_ONE entry and closes it after the ball's predicted
     * release. While open, the target and the fused pose's offset are latched.
     */
    public void setFeedWindow(boolean open) {
        feedWindow = open;
    }

    /** A new OpMode: cold start, nudges and warm state cleared. */
    public void reset() {
        for (int i = 0; i < 3; i++) {
            warmValid[i] = false;
            nudgeV[i] = 0.0;
            nudgePsi[i] = 0.0;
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

    /** The persistent nudge of a slot (fractional speed, rad). */
    public double nudgeV(int slot) {
        return nudgeV[slot];
    }

    public double nudgePsi(int slot) {
        return nudgePsi[slot];
    }

    /** Tests only: sets a slot's persistent nudge, clamped to its bounds as the update would. */
    void setNudge(int slot, double vRel, double psiRad) {
        nudgeV[slot] = Math.max(-p.nudgeMaxVRel, Math.min(p.nudgeMaxVRel, vRel));
        nudgePsi[slot] = Math.max(-p.nudgeMaxPsiRad, Math.min(p.nudgeMaxPsiRad, psiRad));
    }

    /** Solve and check in one call (the loop's step 8). */
    public void step(ShotInputs in, ShotSolution out) {
        solve(in, out);
        verify(in, out);
    }

    // ------------------------------------------------------------------------------------------------- solve

    /** Sections 9.3 to 9.5 and 9.7: fills the command part of {@code out}. */
    public void solve(ShotInputs in, ShotSolution out) {
        boolean swapped = applySwaps();
        out.clear();
        trans = 0;
        apTransBase = aperture.transcendentalCalls;
        lookupBase = totalLookups();
        unc.resetCounts();
        lastRk4Steps = 0;
        lastDerivCalls = 0;
        liftAdviceRan = false;
        usedCameraAim = false;
        crossCheckAgree = true;
        pMakePollen = Double.NaN;
        pMakeNectar = Double.NaN;
        checkA.clear();
        checkB.clear();
        checkB2.clear();
        arc.clear();
        arcSecond.clear();
        first.clear();
        second.clear();
        loopCount++;
        if (loopCount % Math.max(1, p.liftAdvicePeriod) == 0) {
            liftAdviceDue = true;
        }
        double dt = Double.isNaN(lastT) ? 0.0 : in.tNowS - lastT;
        trackOdometry(in, dt);
        lastT = in.tNowS;

        // the target (latched inside the feed window)
        ShotTarget target = in.target;
        latchTarget = false;
        latchPose = false;
        if (feedWindow) {
            if (!latched) {
                latched = true;
                latchedTarget.copyFrom(in.target);
                latchX = in.xM;
                latchY = in.yM;
                latchTheta = in.thetaRad;
                latchOdoX = odoX;
                latchOdoY = odoY;
                latchOdoTheta = odoTheta;
            }
            target = latchedTarget;
            latchTarget = true;
            latchPose = true;
        } else {
            latched = false;
        }
        BallType piece = in.piece == null ? BallType.UNKNOWN : in.piece;
        out.piece = piece;
        boolean lob = target.kind == ShotTarget.KIND_FLOWER_TOP;
        boolean unknown = piece == BallType.UNKNOWN && !lob;
        lastUnknown = unknown;
        if (!target.valid || target.kind == ShotTarget.KIND_NONE) {
            out.noShotBits = NoShotReason.NO_TARGET;
            forceCold = true;
            finishCounts(out);
            return;
        }
        int slot = lob ? SLOT_LOB : (piece.isNectar() ? SLOT_NECTAR : SLOT_POLLEN);
        int pieceIdx = slot == SLOT_POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
        if (surfaces[slot] == null) {
            out.noShotBits = NoShotReason.OUT_OF_SURFACE;
            forceCold = true;
            finishCounts(out);
            return;
        }

        // the pose used (the latched offset plus live odometry inside the feed window)
        double x = in.xM;
        double y = in.yM;
        double th = in.thetaRad;
        if (latchPose) {
            x = latchX + (odoX - latchOdoX);
            y = latchY + (odoY - latchOdoY);
            th = latchTheta + (odoTheta - latchOdoTheta);
        }

        // cold start (9.5)
        boolean cold = forceCold || swapped || !warmValid[slot] || !haveLast || !target.sameTargetAs(lastTarget)
                || piece != lastPiece;
        if (!cold && haveLast) {
            double ex = x - (lastPoseX + in.vxMps * dt);
            double ey = y - (lastPoseY + in.vyMps * dt);
            if (ex * ex + ey * ey > p.poseJumpColdM * p.poseJumpColdM) {
                cold = true;
            }
        }
        if (cold) {
            nudgeV[slot] = 0.0;
            nudgePsi[slot] = 0.0;
        }
        lastCold = cold;
        out.coldStart = cold;

        // 1-2: tau and the robot at release
        tauS = tau(in, pieceIdx);
        predict(in, x, y, th, tauS);
        cameraAimNow = cam != null && !lob && cam.active(in);
        extraAz = 0.0;
        extraRange = 0.0;
        usedCameraAim = cameraAimNow;

        // 3: the passes
        solvePiece(in, target, slot, pieceIdx, cold, MAX_PASSES, first, in.turretRad, in.hoodRad);
        if (unknown && surfaces[SLOT_NECTAR] != null) {
            // the second piece: one warm pass from the first piece's elevation and release state
            warmTheta[SLOT_NECTAR] = first.feasible ? first.thetaG : warmTheta[SLOT_NECTAR];
            boolean secondCold = !first.feasible && !warmValid[SLOT_NECTAR];
            double psi0 = first.feasible ? first.psiC : in.turretRad;
            double hood0 = first.feasible ? first.hood : in.hoodRad;
            solvePiece(in, target, SLOT_NECTAR, ShotParams.NECTAR, secondCold, 1, second, psi0, hood0);
        }

        // 4: hysteresis is inside solvePiece; the command with the nudge and the snaps
        PieceSol s = first;
        out.passes = s.passes;
        out.converged = s.converged;
        boolean feasible = s.feasible && s.converged;
        int bits = s.bits;
        if (s.feasible && !s.converged) {
            bits |= NoShotReason.NOT_CONVERGED;
        }
        double wheel = s.wheel * (1.0 + nudgeV[slot]);
        if (unknown) {
            if (second.feasible) {
                wheel = 0.5 * (s.wheel * (1.0 + nudgeV[SLOT_POLLEN]) + second.wheel * (1.0 + nudgeV[SLOT_NECTAR]));
            } else {
                feasible = false;
                bits |= second.bits;
            }
        }
        double omegaMax = wheelMax(in);
        if (feasible && wheel > omegaMax) {
            feasible = false;
            bits |= NoShotReason.WHEEL_LIMIT;
        }
        double psiCmd = s.psiC + nudgePsi[slot];
        if (s.feasible && Math.abs(psiCmd) > QbConfig.Turret.SOFT_LIMIT_RAD) {
            feasible = false;
            bits |= NoShotReason.TURRET_LIMIT;
        }
        double hoodCmd = snapHood(s.hood);
        if (lastWheelCmd > 0.0 && Math.abs(wheel - lastWheelCmd) < p.snapWheelRel * lastWheelCmd) {
            wheel = lastWheelCmd;
        }
        out.feasible = feasible;
        out.noShotBits = feasible ? 0 : (bits == 0 ? NoShotReason.OUT_OF_SURFACE : bits);
        out.thetaGRad = s.thetaG;
        if (s.feasible) {
            out.wheelRadPerS = wheel;
            out.hoodRad = hoodCmd;
            out.turretRad = psiCmd;
            out.shooterSpeedMps = s.vs;
            lastWheelCmd = wheel;
            lastPsiCmd[slot] = s.psiC;
            lastHoodCmd[slot] = s.hood;
            warmTheta[slot] = s.thetaG;
            warmValid[slot] = true;
            if (unknown && second.feasible) {
                lastPsiCmd[SLOT_NECTAR] = second.psiC;
                lastHoodCmd[SLOT_NECTAR] = second.hood;
                warmTheta[SLOT_NECTAR] = second.thetaG;
                warmValid[SLOT_NECTAR] = true;
            }
        } else {
            // best effort: the turret along the bearing (clamped), the hood and wheel held (9.7)
            out.turretRad = clampTurret(nearTurret(bearingPsi(s), in));
            out.hoodRad = lastHoodCmd[slot] != 0.0 ? lastHoodCmd[slot] : 0.5 * (QbConfig.Hood.SOFT_LOW_RAD
                    + QbConfig.Hood.SOFT_HIGH_RAD);
            out.wheelRadPerS = lastWheelCmd;
            warmValid[slot] = false;
        }
        forceCold = !s.feasible || s.edge;
        out.releaseX = s.px;
        out.releaseY = s.py;
        out.releaseZ = s.pz;
        out.releaseTimeS = in.tNowS + tauS;
        out.launchVx = s.usx + s.vLx;
        out.launchVy = s.usy + s.vLy;
        out.launchVz = s.usz + s.vLz;
        out.tofS = s.tof;
        out.descentRad = s.descent;
        out.arriveMps = s.arrive;
        out.sigmaLat = s.sigLat;
        out.sigmaVert = s.sigVert;
        out.nudgeV = nudgeV[slot];
        out.nudgePsi = nudgePsi[slot];

        // 5: the turret feedforward from the turret point (S7)
        psiDotFF = turretFeedforward(s, target);
        out.turretRateRadPerS = psiDotFF;

        // lift advice (9.8): surface-only, never on a cold or UNKNOWN loop
        if (liftAdviceDue && !cold && !unknown && s.feasible && !lob) {
            liftAdvice(in, target, slot, pieceIdx, s);
            liftAdviceDue = false;
        }
        out.liftAdviceScore = liftAdviceScore;

        lastTarget.copyFrom(target);
        lastPiece = piece;
        lastPoseX = x;
        lastPoseY = y;
        haveLast = true;
        finishCounts(out);
    }

    /** One piece's passes (9.3 step 3), with hysteresis. */
    private void solvePiece(ShotInputs in, ShotTarget t, int slot, int pieceIdx, boolean cold, int maxPasses,
                            PieceSol s, double psi0, double hood0) {
        s.clear();
        s.slot = slot;
        s.piece = pieceIdx;
        ShotSurface surf = surfaces[slot];
        boolean raised = KickerFeed.raised(in.liftM);
        double feedMps = feed.speed(raised);
        double lift = in.liftKnown ? in.liftM : 0.0;
        double dAlpha = p.dalphaRad(pieceIdx);
        double hoodHi = slot == SLOT_LOB ? QbConfig.Hood.STOP_HIGH_RAD : QbConfig.Hood.SOFT_HIGH_RAD;
        // launch elevation = the CAD table's elevation at the hood angle + dAlpha (5.3, 5.5; M4 review fix: the same
        // definition as ShotFit and the truth sim, so a fitted dAlpha means one thing)
        sinHoodLo = StrictMath.sin(ReleaseGeometry.elevationRad(pieceIdx, QbConfig.Hood.SOFT_LOW_RAD) + dAlpha);
        sinHoodHi = StrictMath.sin(ReleaseGeometry.elevationRad(pieceIdx, hoodHi) + dAlpha);
        sinBetaMin = StrictMath.sin(t.betaMinRad);
        cosApproach = StrictMath.cos(t.approachLimitRad);
        measuredHoodSin = StrictMath.sin(ReleaseGeometry.elevationRad(pieceIdx, in.hoodFeedbackValid ? in.hoodRad : hood0)
                + dAlpha);
        trans += 5;
        // the first pass starts from the last command (warm), the given angles (the second piece), or the measured ones
        double psiK = psi0;
        double hoodK = hood0;
        if (maxPasses > 1) {
            psiK = cold ? (in.turretValid ? in.turretRad : psi0) : lastPsiCmd[slot];
            hoodK = cold ? (in.hoodFeedbackValid ? in.hoodRad : hood0) : lastHoodCmd[slot];
        }
        double prevX = Double.NaN;
        double prevY = 0.0;
        double prevZ = 0.0;
        boolean anyFeasible = false;
        s.converged = false;
        lastReleaseMoveM = Double.NaN;
        for (int pass = 0; pass < maxPasses; pass++) {
            ReleaseGeometry.pointInField(relRobotX, relRobotY, relRobotTheta, psiK, hoodK, lift, pieceIdx, tmp);
            trans += 4;
            if (pass > 0) {
                double mx = tmp.x - prevX;
                double my = tmp.y - prevY;
                double mz = tmp.z - prevZ;
                lastReleaseMoveM = Math.sqrt(mx * mx + my * my + mz * mz);
                if (lastReleaseMoveM < p.releaseTolM) {
                    s.converged = true;
                    break;
                }
            }
            prevX = tmp.x;
            prevY = tmp.y;
            prevZ = tmp.z;
            s.passes = pass + 1;
            if (!passOnce(in, t, s, surf, slot, pieceIdx, raised, feedMps, cold, tmp)) {
                anyFeasible = false;
                break;
            }
            anyFeasible = true;
            psiK = s.psiC;
            hoodK = s.hood;
        }
        if (anyFeasible && !s.converged) {
            if (maxPasses == 1) {
                s.converged = true; // the second piece's single warm pass (9.9) starts from a converged point
            } else {
                ReleaseGeometry.pointInField(relRobotX, relRobotY, relRobotTheta, psiK, hoodK, lift, pieceIdx, tmp);
                trans += 4;
                double mx = tmp.x - prevX;
                double my = tmp.y - prevY;
                double mz = tmp.z - prevZ;
                lastReleaseMoveM = Math.sqrt(mx * mx + my * my + mz * mz);
                s.converged = lastReleaseMoveM < p.releaseTolM;
            }
        }
        s.feasible = anyFeasible;
    }

    /** One pass at release point {@code rp}: candidates, golden steps, hysteresis; false when none is feasible. */
    private boolean passOnce(ShotInputs in, ShotTarget t, PieceSol s, ShotSurface surf, int slot, int pieceIdx,
                             boolean raised, double feedMps, boolean cold, Vec3 rp) {
        s.px = rp.x;
        s.py = rp.y;
        s.pz = rp.z;
        // v_L = v_r + omega_r z x (P - r_r) + psiDot z x (P - T_r)
        double ax = relRobotX + cosThR * QbConfig.Turret.AXIS_X_M - sinThR * QbConfig.Turret.AXIS_Y_M;
        double ay = relRobotY + sinThR * QbConfig.Turret.AXIS_X_M + cosThR * QbConfig.Turret.AXIS_Y_M;
        s.vLx = relVx - relOmega * (rp.y - relRobotY) - psiDotFF * (rp.y - ay);
        s.vLy = relVy + relOmega * (rp.x - relRobotX) + psiDotFF * (rp.x - ax);
        s.vLz = 0.0;
        // D = C - P, or the camera's vector (11.4)
        if (cameraAimNow) {
            trans += 4; // the lens at capture
        }
        if (cameraAimNow && cam.aimVector(in, rp.x, rp.y, rp.z, camD)) {
            s.dx = camD.x;
            s.dy = camD.y;
            s.dz = camD.z;
        } else {
            if (cameraAimNow) {
                usedCameraAim = false; // no usable camera vector: the gate then sees the untrusted pose
            }
            s.dx = t.aim.x - rp.x;
            s.dy = t.aim.y - rp.y;
            s.dz = t.aim.z - rp.z;
            if (cam != null && slot != SLOT_LOB && in.poseTrusted && cam.fresh(in)) {
                // the live cross-check (11.3): a disagreement widens the budget so P(make) drops honestly
                crossCheckAgree = cam.crossCheck(in, rp.x, rp.y, rp.z, t.aim.x, t.aim.y, t.aim.z);
                extraAz = cam.extraAzRad;
                extraRange = cam.extraRangeM;
                trans += 5; // the lens at capture (4) and the bearing difference (1)
            }
        }
        s.rangeM = Math.sqrt(s.dx * s.dx + s.dy * s.dy);
        if (!(s.rangeM > 1e-6)) {
            s.bits |= NoShotReason.OUT_OF_RANGE_NEAR;
            return false;
        }
        s.cosPhi = s.dx / s.rangeM;
        s.sinPhi = s.dy / s.rangeM;
        // the side and approach checks (a CELL's normal has a horizontal part)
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
        surf.prepare(s.rangeM, s.dz, cursor);
        if (!cursor.preparedOk()) {
            s.bits |= cursor.prepReason == 0 ? NoShotReason.OUT_OF_SURFACE : cursor.prepReason;
            return false;
        }
        // the aim point the candidates are scored at (moved with the camera vector when it is used)
        double aimX = rp.x + s.dx;
        double aimY = rp.y + s.dy;
        double aimZ = rp.z + s.dz;
        double rb = surf.ball().radiusM;
        boolean lob = slot == SLOT_LOB;
        // candidates
        int n;
        double lo;
        double step;
        int keepIdx = -1;
        if (cold) {
            n = Math.max(2, Math.min(p.coldCount, MAX_CAND - 2));
            lo = COLD_LO_RAD;
            step = (COLD_HI_RAD - COLD_LO_RAD) / (n - 1);
        } else {
            int half = (int) Math.round(p.warmSpanRad / p.warmStepRad);
            n = Math.min(2 * half + 1, MAX_CAND - 2);
            half = n / 2;
            step = p.warmStepRad;
            lo = warmTheta[slot] - half * step;
            keepIdx = half;
        }
        int best = -1;
        for (int i = 0; i < n; i++) {
            cTheta[i] = lo + i * step;
            evalCandidate(in, t, s, surf, i, cTheta[i], pieceIdx, raised, feedMps, lob, rb, aimX, aimY, aimZ);
            if (cOk[i] && (best < 0 || better(i, best))) {
                best = i;
            }
        }
        if (best < 0) {
            return false;
        }
        // 2 golden-section steps between the best's neighbors (not at an end)
        int g = n;
        boolean edge = best == 0 || best == n - 1;
        s.edge = !cold && edge;
        if (!edge) {
            double a = cTheta[best - 1];
            double b = cTheta[best];
            double c = cTheta[best + 1];
            int bi = best;
            for (int k = 0; k < 2; k++) {
                double xg = (c - b) >= (b - a) ? b + GOLD * (c - b) : b - GOLD * (b - a);
                cTheta[g] = xg;
                evalCandidate(in, t, s, surf, g, xg, pieceIdx, raised, feedMps, lob, rb, aimX, aimY, aimZ);
                if (cOk[g] && better(g, bi)) {
                    if (xg > b) {
                        a = b;
                    } else {
                        c = b;
                    }
                    b = xg;
                    bi = g;
                } else if (xg > b) {
                    c = xg;
                } else {
                    a = xg;
                }
                g++;
            }
            best = bi;
        }
        // hysteresis (9.3 step 4): keep last loop's elevation unless the new best is clearly better
        if (keepIdx >= 0 && cOk[keepIdx] && best != keepIdx && cScore[best] < cScore[keepIdx] + p.hysteresisScore) {
            best = keepIdx;
        }
        // the chosen candidate from the stored values (no further lookup)
        fill(in, t, s, best, pieceIdx, raised, feedMps, lob);
        return s.feasible;
    }

    private boolean better(int i, int j) {
        double di = cScore[i] - cScore[j];
        if (di > p.tieScore) {
            return true;
        }
        if (di < -p.tieScore) {
            return false;
        }
        if (cVs[i] != cVs[j]) {
            return cVs[i] < cVs[j];
        }
        return Math.abs(cHoodSin[i] - measuredHoodSin) < Math.abs(cHoodSin[j] - measuredHoodSin);
    }

    /** Scores one candidate into the candidate arrays (one lookup, no transcendental call). */
    private void evalCandidate(ShotInputs in, ShotTarget t, PieceSol s, ShotSurface surf, int i, double thetaG,
                               int pieceIdx, boolean raised, double feedMps, boolean lob, double rb, double aimX,
                               double aimY, double aimZ) {
        cOk[i] = false;
        cScore[i] = Double.NEGATIVE_INFINITY;
        cBits[i] = 0;
        if (!surf.lookup(cursor, thetaG)) {
            cBits[i] = cursor.reason;
            s.bits |= cursor.reason;
            return;
        }
        if (cursor.descentRad < t.descentMinRad || cursor.descentRad > t.descentMaxRad) {
            s.bits |= NoShotReason.DESCENT;
            return;
        }
        if (cursor.arriveMps > t.arriveMaxMps) {
            s.bits |= NoShotReason.ARRIVAL;
            return;
        }
        if (cursor.tofS > TOF_MAX_S) {
            s.bits |= NoShotReason.OUT_OF_RANGE_FAR;
            return;
        }
        sinCos(thetaG, sc);
        double ct = sc[0];
        double st = sc[1];
        double vg = cursor.vgMps;
        double usx = vg * ct * s.cosPhi - s.vLx;
        double usy = vg * ct * s.sinPhi - s.vLy;
        double usz = vg * st - s.vLz;
        double vs = Math.sqrt(usx * usx + usy * usy + usz * usz);
        double sinA = usz / vs;
        if (sinA < sinHoodLo) {
            s.bits |= NoShotReason.HOOD_LIMIT_LOW;
            return;
        }
        if (sinA > sinHoodHi) {
            s.bits |= NoShotReason.HOOD_LIMIT_HIGH;
            return;
        }
        double wheel = launch.wheelFor(pieceIdx, trims.commandSpeed(vs, pieceIdx, raised, s.rangeM), feedMps);
        if (!(wheel > 0.0) || wheel > wheelMax(in)) {
            s.bits |= NoShotReason.WHEEL_LIMIT;
            return;
        }
        sinCos(cursor.descentRad, sc);
        double cd = sc[0];
        double sd = sc[1];
        double ux = cd * s.cosPhi;
        double uy = cd * s.sinPhi;
        double uz = -sd;
        if (-(ux * t.normal.x + uy * t.normal.y + uz * t.normal.z) < sinBetaMin) {
            s.bits |= NoShotReason.OFF_AXIS;
            return;
        }
        aperture.margins(t, aimX, aimY, aimZ, ux, uy, uz, rb, scoreRes);
        unc.budget(in, pieceIdx, tauS, cursor.tofS, s.rangeM, s.cosPhi, s.sinPhi, cd, sd, vg, cursor.dzdvS,
                cursor.dzdthM, s.vLx, s.vLy, cameraAimNow, extraAz, extraRange, lob, budget);
        double mLat = Math.min(scoreRes.mLatPlus, scoreRes.mLatMinus);
        double mVert = Math.min(scoreRes.mVertPlus, scoreRes.mVertMinus);
        double score = Math.min(mLat / budget.sigmaLatM, mVert / budget.sigmaVertM);
        if (!Double.isFinite(score)) {
            return;
        }
        cOk[i] = true;
        cScore[i] = score;
        cVs[i] = vs;
        cHoodSin[i] = sinA;
        cVg[i] = vg;
        cTof[i] = cursor.tofS;
        cDesc[i] = cursor.descentRad;
        cArr[i] = cursor.arriveMps;
        cDzdv[i] = cursor.dzdvS;
        cDzdth[i] = cursor.dzdthM;
    }

    /** Fills the piece solution from candidate {@code i}'s stored values (the two angle calls). */
    private void fill(ShotInputs in, ShotTarget t, PieceSol s, int i, int pieceIdx, boolean raised, double feedMps,
                      boolean lob) {
        double thetaG = cTheta[i];
        s.feasible = false;
        sinCos(thetaG, sc);
        double vg = cVg[i];
        s.thetaG = thetaG;
        s.score = cScore[i];
        s.vg = vg;
        s.tof = cTof[i];
        s.descent = cDesc[i];
        s.arrive = cArr[i];
        s.dzdv = cDzdv[i];
        s.dzdth = cDzdth[i];
        s.usx = vg * sc[0] * s.cosPhi - s.vLx;
        s.usy = vg * sc[0] * s.sinPhi - s.vLy;
        s.usz = vg * sc[1] - s.vLz;
        s.vs = Math.sqrt(s.usx * s.usx + s.usy * s.usy + s.usz * s.usz);
        s.wheel = launch.wheelFor(pieceIdx, trims.commandSpeed(s.vs, pieceIdx, raised, s.rangeM), feedMps);
        double alphaS = StrictMath.asin(s.usz / s.vs);
        double az = StrictMath.atan2(s.usy, s.usx);
        trans += 2;
        s.hood = ReleaseGeometry.hoodForElevation(pieceIdx, alphaS - p.dalphaRad(pieceIdx));
        double psiW = trims.commandAzimuth(az - relRobotTheta - Math.PI - p.dpsiRad, pieceIdx, raised, s.rangeM);
        double psi = unwrapNear(psiW, in.turretValid ? in.turretRad : 0.0);
        if (Double.isNaN(psi)) {
            s.bits |= NoShotReason.TURRET_LIMIT;
            s.psiC = clampTurret(nearTurret(psiW, in));
            return;
        }
        s.psiC = psi;
        sinCos(s.descent, sc);
        unc.budget(in, pieceIdx, tauS, s.tof, s.rangeM, s.cosPhi, s.sinPhi, sc[0], sc[1], vg, s.dzdv, s.dzdth,
                s.vLx, s.vLy, cameraAimNow, extraAz, extraRange, lob, budget);
        s.sigLat = budget.sigmaLatM;
        s.sigVert = budget.sigmaVertM;
        s.feasible = true;
    }

    // ------------------------------------------------------------------------------------------------- check

    /** Section 9.6: runs A and B, P(make), the arc; fills the check part of {@code io}. */
    public void verify(ShotInputs in, ShotSolution io) {
        int stepsBefore = 0;
        long derivBefore = derivTotal();
        PieceSol s = first;
        if (!s.feasible) {
            io.verified = false;
            lastDerivCalls = derivTotal() - derivBefore;
            io.rk4Steps = lastRk4Steps;
            finishTrans();
            return;
        }
        ShotTarget t = targetForCheck(in, s);
        boolean raised = KickerFeed.raised(in.liftM);
        double feedMps = feed.speed(raised);
        boolean still = leadDeadZone && settled(in, io);
        int steps = stepsBefore;

        // run A: the command (model check) and the nudge
        if (!lastUnknown && !still) {
            steps += runCommand(in, t, s, raised, feedMps, checkA);
            updateNudge(in, s, checkA, false);
            io.biasLatA = checkA.biasLatM;
            io.biasVertA = checkA.biasVertM;
        }
        // run B: the measured mechanisms pushed to release (the gate check)
        steps += runMeasured(in, t, s, s.slot, s.piece, raised, feedMps, checkB, arc, crossing);
        if (still && !lastUnknown) {
            updateNudge(in, s, checkB, true);
            io.biasLatA = checkB.biasLatM;
            io.biasVertA = checkB.biasVertM;
        }
        double rb = surfaces[s.slot].ball().radiusM;
        double pm = checkB.entering && checkB.descentOk && checkB.arriveOk && checkB.pathClear
                ? unc.pMake(checkB, rb, s.sigLat, s.sigVert) : 0.0;
        if (lastUnknown && second.feasible) {
            steps += runMeasured(in, t, second, SLOT_NECTAR, ShotParams.NECTAR, raised, feedMps, checkB2, arcSecond,
                    crossing2);
            double rb2 = surfaces[SLOT_NECTAR].ball().radiusM;
            double pm2 = checkB2.entering && checkB2.descentOk && checkB2.arriveOk && checkB2.pathClear
                    ? unc.pMake(checkB2, rb2, second.sigLat, second.sigVert) : 0.0;
            pMakePollen = pm;
            pMakeNectar = pm2;
            pm = Math.min(pm, pm2);
        } else if (lastUnknown) {
            pMakePollen = pm;
            pm = 0.0;
        }
        io.pMake = pm;
        io.verified = true;
        vertPerVRel = s.dzdv * cosDescent(s) * s.vg;
        verifyRangeM = s.rangeM;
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
        lastRk4Steps = steps;
        io.rk4Steps = steps;
        lastDerivCalls = derivTotal() - derivBefore;
        finishTrans();
    }

    /**
     * Run A may be skipped only when run B flies the same state as the command (9.6: "the two runs fly the same state
     * apart from the nudge"): the turret and hood not moving and on their commands, the hood feedback valid, and the
     * observed wheel within its at-speed band of the command. Otherwise run B's bias is tracking error, which must never
     * move the nudge (M4 review fix). NaN fails every comparison, so a missing reading is "not settled".
     */
    private boolean settled(ShotInputs in, ShotSolution cmd) {
        if (!(Math.abs(in.turretRateRadPerS) < SETTLED_RATE_RAD_PER_S)
                || !(Math.abs(in.hoodRateRadPerS) < SETTLED_RATE_RAD_PER_S)) {
            return false;
        }
        if (!in.turretValid || !(Math.abs(in.turretRad - cmd.turretRad) <= SETTLED_TURRET_RAD)) {
            return false;
        }
        if (!in.hoodFeedbackValid || !(Math.abs(in.hoodRad - cmd.hoodRad) <= SETTLED_HOOD_RAD)) {
            return false;
        }
        return in.wheelValid && cmd.wheelRadPerS > 0.0
                && Math.abs(in.wheelRadPerS - cmd.wheelRadPerS) <= SETTLED_WHEEL_REL * cmd.wheelRadPerS;
    }

    private final Crossing crossing2 = new Crossing();
    private final Crossing crossingA = new Crossing();

    /** The check's target: the real one, or moved so its aim point is the camera's (11.4). */
    private ShotTarget targetForCheck(ShotInputs in, PieceSol s) {
        ShotTarget t = latched ? latchedTarget : in.target;
        if (!usedCameraAim) {
            return t;
        }
        work.copyFrom(t);
        double ox = (s.px + s.dx) - t.aim.x;
        double oy = (s.py + s.dy) - t.aim.y;
        double oz = (s.pz + s.dz) - t.aim.z;
        work.aim.set(t.aim.x + ox, t.aim.y + oy, t.aim.z + oz);
        work.origin.set(t.origin.x + ox, t.origin.y + oy, t.origin.z + oz);
        for (int k = 0; k < work.obstacleCount; k++) {
            work.obsAx[k] += ox;
            work.obsAy[k] += oy;
            work.obsAz[k] += oz;
            work.obsBx[k] += ox;
            work.obsBy[k] += oy;
            work.obsBz[k] += oz;
        }
        work.ringTopZM += oz;
        return work;
    }

    /** Run A: the command without the nudge, trims applied once. Returns the steps. */
    private int runCommand(ShotInputs in, ShotTarget t, PieceSol s, boolean raised, double feedMps,
                           ApertureCheck.Result out) {
        int slot = s.slot;
        int piece = s.piece;
        double vExit = trims.trueSpeed(launch.exitSpeed(piece, s.wheel, feedMps), piece, raised, s.rangeM);
        double alpha = ReleaseGeometry.elevationRad(piece, snapHood(s.hood)) + p.dalphaRad(piece);
        double heading = trims.trueAzimuth(relRobotTheta + Math.PI + s.psiC + p.dpsiRad, piece, raised, s.rangeM);
        return fly(slot, piece, s.px, s.py, s.pz, vExit, alpha, heading, s.vLx, s.vLy, s.vLz, s.wheel, t, out,
                null, crossingA);
    }

    /** Run B: the measured mechanisms at release. Returns the steps. */
    private int runMeasured(ShotInputs in, ShotTarget t, PieceSol s, int slot, int piece, boolean raised,
                            double feedMps, ApertureCheck.Result out, ShotArc arcOut, Crossing cOut) {
        double psiRel = clampTurret(in.turretRad + in.turretRateRadPerS * tauS);
        double hoodRel = in.hoodRad + in.hoodRateRadPerS * tauS;
        hoodRel = Math.max(QbConfig.Hood.STOP_LOW_RAD, Math.min(QbConfig.Hood.STOP_HIGH_RAD, hoodRel));
        double wheelRel = in.wheelValid && in.wheelAtReleaseRadPerS > 0.0 ? in.wheelAtReleaseRadPerS
                : (in.wheelValid ? in.wheelRadPerS : 0.0);
        double lift = in.liftKnown ? in.liftM : 0.0;
        ReleaseGeometry.pointInField(relRobotX, relRobotY, relRobotTheta, psiRel, hoodRel, lift, piece, rel);
        trans += 4;
        // v_L with the measured turret rate
        double ax = relRobotX + cosThR * QbConfig.Turret.AXIS_X_M - sinThR * QbConfig.Turret.AXIS_Y_M;
        double ay = relRobotY + sinThR * QbConfig.Turret.AXIS_X_M + cosThR * QbConfig.Turret.AXIS_Y_M;
        double vLx = relVx - relOmega * (rel.y - relRobotY) - in.turretRateRadPerS * (rel.y - ay);
        double vLy = relVy + relOmega * (rel.x - relRobotX) + in.turretRateRadPerS * (rel.x - ax);
        double vExit = wheelRel > 0.0
                ? trims.trueSpeed(launch.exitSpeed(piece, wheelRel, feedMps), piece, raised, s.rangeM) : 0.0;
        double alpha = ReleaseGeometry.elevationRad(piece, hoodRel) + p.dalphaRad(piece);
        double heading = trims.trueAzimuth(relRobotTheta + Math.PI + psiRel + p.dpsiRad, piece, raised, s.rangeM);
        return fly(slot, piece, rel.x, rel.y, rel.z, vExit, alpha, heading, vLx, vLy, 0.0, wheelRel, t, out, arcOut,
                cOut);
    }

    /** One RK4 run to the target plane and its aperture check; returns the steps. */
    private int fly(int slot, int piece, double px, double py, double pz, double vExit, double alpha, double heading,
                    double vLx, double vLy, double vLz, double wheel, ShotTarget t, ApertureCheck.Result out,
                    ShotArc arcOut, Crossing cOut) {
        FlightModel f = flight[slot];
        double ca = StrictMath.cos(alpha);
        double sa = StrictMath.sin(alpha);
        double ch = StrictMath.cos(heading);
        double sh = StrictMath.sin(heading);
        trans += 4;
        double vx = vExit * ca * ch + vLx;
        double vy = vExit * ca * sh + vLy;
        double vz = vExit * sa + vLz;
        // backspin about the shooter's horizontal axis: w_hat = f x z, f the shooter's horizontal direction
        double spin = launch.spinRadPerS(piece, wheel);
        f.setLaunch(px, py, pz, vx, vy, vz, spin * sh, -spin * ch, 0.0);
        f.runToPlane(t.kind == ShotTarget.KIND_FLOWER_TOP ? t.origin : t.aim, t.normal, RUN_MAX_TIME_S, cOut);
        int steps = f.lastStepCount();
        if (arcOut != null) {
            arcOut.fill(f);
        }
        if (cOut.found) {
            aperture.evaluate(t, cOut, surfaces[slot].ball().radiusM, arcOut == null ? null : arcOut.xyz,
                    arcOut == null ? 0 : ShotArc.POINTS, out);
            if (arcOut == null) {
                out.pathClear = true; // run A checks the model only; the path is run B's
                out.make = out.entering && out.inside && out.betaOk && out.descentOk && out.arriveOk;
            }
        } else {
            out.clear();
        }
        return steps;
    }

    /** Moves the persistent nudge from a run's bias (9.6): low pass, rate limit, clamp. */
    private void updateNudge(ShotInputs in, PieceSol s, ApertureCheck.Result r, boolean flownWithNudge) {
        if (!r.entering) {
            return;
        }
        int slot = s.slot;
        double baseV = flownWithNudge ? nudgeV[slot] : 0.0;
        double baseP = flownWithNudge ? nudgePsi[slot] : 0.0;
        double denom = s.dzdv * cosDescent(s) * s.vg;
        double targetV = Math.abs(denom) > 1e-9 ? baseV - r.biasVertM / denom : nudgeV[slot];
        // lateral: the crossing's offset to the left of the shot, per radian of azimuth at range R
        double latL = lateralLeft(s, r);
        double targetPsi = s.rangeM > 1e-6 ? baseP - latL / s.rangeM : nudgePsi[slot];
        double dt = in.tNowS - nudgeT;
        nudgeT = in.tNowS;
        if (!(dt > 0.0) || dt > NUDGE_DT_MAX_S) {
            dt = NUDGE_DT_MAX_S;
        }
        double k = dt / (p.nudgeTauS + dt);
        double dv = limit(k * (targetV - nudgeV[slot]), p.nudgeRateVRel);
        double dp = limit(k * (targetPsi - nudgePsi[slot]), p.nudgeRatePsiRad);
        nudgeV[slot] = limit(nudgeV[slot] + dv, p.nudgeMaxVRel);
        nudgePsi[slot] = limit(nudgePsi[slot] + dp, p.nudgeMaxPsiRad);
    }

    private double nudgeT = Double.NaN;

    private double cosDescent(PieceSol s) {
        sinCos(s.descent, sc);
        return sc[0];
    }

    /**
     * The check's lateral bias as an offset to the left of the shot (+ = left, the way a larger turret angle moves it).
     * The check's lateral axis is the target's width axis made square to the path; its sign against "left" is taken
     * from the shot's horizontal direction.
     */
    private double lateralLeft(PieceSol s, ApertureCheck.Result r) {
        // left of the horizontal shot direction (cosPhi, sinPhi) is (-sinPhi, cosPhi); the width axis decides the sign
        ShotTarget t = lastTarget;
        double wl = -s.sinPhi * t.widthAxis.x + s.cosPhi * t.widthAxis.y;
        if (t.kind == ShotTarget.KIND_FLOWER_TOP) {
            return -r.biasLatM; // the cylinder's e1 is the path's right
        }
        return wl >= 0.0 ? r.biasLatM : -r.biasLatM;
    }

    // ------------------------------------------------------------------------------------------------- lift advice

    private void liftAdvice(ShotInputs in, ShotTarget t, int slot, int pieceIdx, PieceSol cur) {
        liftAdviceRan = true;
        boolean raisedNow = KickerFeed.raised(in.liftM);
        double otherLift = raisedNow ? QbConfig.Lift.SOFT_LOW_M : QbConfig.Lift.SOFT_HIGH_M;
        double feedMps = feed.speed(!raisedNow);
        double lift = in.liftKnown ? in.liftM : 0.0;
        advice.clear();
        advice.slot = slot;
        advice.piece = pieceIdx;
        // the release point moves up or down with the lift; the rest of the pass is the current one's
        rel.set(cur.px, cur.py, cur.pz + (otherLift - lift));
        boolean ok = passOnceAdvice(in, t, advice, surfaces[slot], slot, pieceIdx, !raisedNow, feedMps, cur, rel);
        liftAdviceCurrentScore = cur.score;
        liftAdviceScore = ok ? advice.score - cur.score : Double.NEGATIVE_INFINITY;
    }

    /** One warm, surface-only pass (no RK4, no angle calls) for lift advice: at most 9 lookups. */
    private boolean passOnceAdvice(ShotInputs in, ShotTarget t, PieceSol s, ShotSurface surf, int slot, int pieceIdx,
                                   boolean raised, double feedMps, PieceSol cur, Vec3 rp) {
        s.px = rp.x;
        s.py = rp.y;
        s.pz = rp.z;
        s.vLx = cur.vLx;
        s.vLy = cur.vLy;
        s.vLz = cur.vLz;
        s.dx = cur.dx;
        s.dy = cur.dy;
        s.dz = cur.dz - (rp.z - cur.pz);
        s.rangeM = cur.rangeM;
        s.cosPhi = cur.cosPhi;
        s.sinPhi = cur.sinPhi;
        surf.prepare(s.rangeM, s.dz, cursor);
        if (!cursor.preparedOk()) {
            return false;
        }
        double aimX = rp.x + s.dx;
        double aimY = rp.y + s.dy;
        double aimZ = rp.z + s.dz;
        double rb = surf.ball().radiusM;
        int half = (int) Math.round(p.warmSpanRad / p.warmStepRad);
        int n = Math.min(2 * half + 1, MAX_CAND - 2);
        half = n / 2;
        double lo = cur.thetaG - half * p.warmStepRad;
        int best = -1;
        for (int i = 0; i < n; i++) {
            cTheta[i] = lo + i * p.warmStepRad;
            evalCandidate(in, t, s, surf, i, cTheta[i], pieceIdx, raised, feedMps, false, rb, aimX, aimY, aimZ);
            if (cOk[i] && (best < 0 || cScore[i] > cScore[best])) {
                best = i;
            }
        }
        if (best < 0) {
            return false;
        }
        int g = n;
        if (best > 0 && best < n - 1) {
            double a = cTheta[best - 1];
            double b = cTheta[best];
            double c = cTheta[best + 1];
            int bi = best;
            for (int k = 0; k < 2; k++) {
                double xg = (c - b) >= (b - a) ? b + GOLD * (c - b) : b - GOLD * (b - a);
                cTheta[g] = xg;
                evalCandidate(in, t, s, surf, g, xg, pieceIdx, raised, feedMps, false, rb, aimX, aimY, aimZ);
                if (cOk[g] && cScore[g] > cScore[bi]) {
                    if (xg > b) {
                        a = b;
                    } else {
                        c = b;
                    }
                    b = xg;
                    bi = g;
                } else if (xg > b) {
                    c = xg;
                } else {
                    a = xg;
                }
                g++;
            }
            best = bi;
        }
        s.score = cScore[best];
        s.thetaG = cTheta[best];
        return true;
    }

    // ------------------------------------------------------------------------------------------------- helpers

    /** tau = readToWriteS + CMD_TO_RELEASE + half a PWM frame (5.6). */
    double tau(ShotInputs in, int pieceIdx) {
        double frame = in.pwmFrameS > 0.0 ? in.pwmFrameS : p.servoFrameS;
        double rtw = in.readToWriteS > 0.0 ? in.readToWriteS : 0.0;
        return rtw + p.cmdToReleaseS(pieceIdx) + 0.5 * frame;
    }

    /** The robot at release (9.3 step 2) into the {@code rel*} fields. */
    void predict(ShotInputs in, double x, double y, double th, double tau) {
        double vx = in.velocityValid ? in.vxMps : 0.0;
        double vy = in.velocityValid ? in.vyMps : 0.0;
        double w = in.velocityValid ? in.omegaRadPerS : 0.0;
        double ax = in.axMps2;
        double ay = in.ayMps2;
        double al = in.alphaRadPerS2;
        double aMax = ACCEL_CLAMP_FACTOR * p.sotmMaxAccelMps2;
        double a = Math.sqrt(ax * ax + ay * ay);
        if (a > aMax && a > 0.0) {
            ax *= aMax / a;
            ay *= aMax / a;
        }
        al = Math.max(-ALPHA_CLAMP_RAD_PER_S2, Math.min(ALPHA_CLAMP_RAD_PER_S2, al));
        double v = Math.sqrt(vx * vx + vy * vy);
        leadDeadZone = v < p.sotmLeadDeadbandMps && Math.abs(w) < p.sotmLeadDeadbandRadPerS;
        if (leadDeadZone) {
            vx = 0.0;
            vy = 0.0;
            w = 0.0;
            ax = 0.0;
            ay = 0.0;
            al = 0.0;
        }
        if (!Double.isFinite(ax) || !Double.isFinite(ay) || !Double.isFinite(al)) {
            ax = 0.0;
            ay = 0.0;
            al = 0.0;
        }
        relRobotX = x + vx * tau + 0.5 * ax * tau * tau;
        relRobotY = y + vy * tau + 0.5 * ay * tau * tau;
        relRobotTheta = th + w * tau + 0.5 * al * tau * tau;
        double tv = tau + p.velTauS;
        relVx = vx + ax * tv;
        relVy = vy + ay * tv;
        relOmega = w + al * tv;
        cosThR = StrictMath.cos(relRobotTheta);
        sinThR = StrictMath.sin(relRobotTheta);
        trans += 2;
    }

    /** The turret feedforward (S7): the turret point's line-of-sight rate minus the chassis yaw rate. */
    private double turretFeedforward(PieceSol s, ShotTarget t) {
        if (!s.feasible && s.rangeM == 0.0) {
            return 0.0;
        }
        double tx = relRobotX + cosThR * QbConfig.Turret.AXIS_X_M - sinThR * QbConfig.Turret.AXIS_Y_M;
        double ty = relRobotY + sinThR * QbConfig.Turret.AXIS_X_M + cosThR * QbConfig.Turret.AXIS_Y_M;
        // D_T = C - T, with C = P + D (the camera's aim point when used)
        double dtx = s.px + s.dx - tx;
        double dty = s.py + s.dy - ty;
        double r2 = dtx * dtx + dty * dty;
        if (!(r2 > 1e-9)) {
            return 0.0;
        }
        double vtx = relVx - relOmega * (ty - relRobotY);
        double vty = relVy + relOmega * (tx - relRobotX);
        double phiDot = (dty * vtx - dtx * vty) / r2;
        return phiDot - relOmega;
    }

    /** The turret angle along the bearing to the target (best effort, 9.7), wrapped. */
    private double bearingPsi(PieceSol s) {
        if (!(s.rangeM > 0.0)) {
            return 0.0;
        }
        double az = StrictMath.atan2(s.sinPhi, s.cosPhi);
        trans++;
        return wrap(az - relRobotTheta - Math.PI);
    }

    /** The one of psi, psi +/- 2 pi inside the soft limits nearest {@code near}; NaN when none is. */
    static double unwrapNear(double psi, double near) {
        double w = wrap(psi);
        double lim = QbConfig.Turret.SOFT_LIMIT_RAD;
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = w + k * 2.0 * Math.PI;
            if (Math.abs(c) <= lim && (Double.isNaN(best) || Math.abs(c - near) < Math.abs(best - near))) {
                best = c;
            }
        }
        return best;
    }

    /**
     * Best effort (9.7): the one of psi, psi +/- 2 pi nearest the current turret (unclamped; the caller clamps), so an
     * infeasible loop never commands a full unwind. The current turret is 0 when its reading is not valid.
     */
    static double nearTurret(double psi, ShotInputs in) {
        double near = in.turretValid ? in.turretRad : 0.0;
        double w = wrap(psi);
        double best = w;
        for (int k = -1; k <= 1; k += 2) {
            double c = w + k * 2.0 * Math.PI;
            if (Math.abs(c - near) < Math.abs(best - near)) {
                best = c;
            }
        }
        return best;
    }

    static double wrap(double a) {
        double r = a % (2.0 * Math.PI);
        if (r > Math.PI) {
            r -= 2.0 * Math.PI;
        } else if (r < -Math.PI) {
            r += 2.0 * Math.PI;
        }
        return r;
    }

    static double clampTurret(double psi) {
        double lim = QbConfig.Turret.SOFT_LIMIT_RAD;
        return psi > lim ? lim : (psi < -lim ? -lim : psi);
    }

    private double snapHood(double hood) {
        if (!(p.snapHoodRad > 0.0)) {
            return hood;
        }
        return Math.rint(hood / p.snapHoodRad) * p.snapHoodRad;
    }

    /** The wheel speed available (rad/s of the main shaft): {@code WHEEL_MAX_FRAC} of free speed, scaled by the battery. */
    double wheelMax(ShotInputs in) {
        double free = QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
        double scale = in.batteryValid && in.batteryV > 0.0 ? Math.min(1.0, in.batteryV / 12.0) : 1.0;
        return p.wheelMaxFrac * free * scale;
    }

    private static double limit(double x, double max) {
        return x > max ? max : (x < -max ? -max : x);
    }

    /**
     * Sine and cosine for the candidate scoring without a library call: a Taylor series on the angle reduced to
     * [-pi/4, pi/4] (error under 1e-15 there), deterministic. Writes cos to {@code out[0]} and sin to {@code out[1]}.
     */
    static void sinCos(double a, double[] out) {
        // reduce to a quadrant
        double q = Math.rint(a / (0.5 * Math.PI));
        double r = a - q * (0.5 * Math.PI);
        double r2 = r * r;
        double s = r * (1.0 - r2 / 6.0 * (1.0 - r2 / 20.0 * (1.0 - r2 / 42.0 * (1.0 - r2 / 72.0 * (1.0 - r2 / 110.0
                * (1.0 - r2 / 156.0 * (1.0 - r2 / 210.0)))))));
        double c = 1.0 - r2 / 2.0 * (1.0 - r2 / 12.0 * (1.0 - r2 / 30.0 * (1.0 - r2 / 56.0 * (1.0 - r2 / 90.0
                * (1.0 - r2 / 132.0 * (1.0 - r2 / 182.0 * (1.0 - r2 / 240.0)))))));
        int k = (int) (((long) q) & 3L);
        switch (k) {
            case 0:
                out[0] = c;
                out[1] = s;
                break;
            case 1:
                out[0] = -s;
                out[1] = c;
                break;
            case 2:
                out[0] = -c;
                out[1] = -s;
                break;
            default:
                out[0] = s;
                out[1] = -c;
        }
    }

    private boolean applySwaps() {
        boolean any = false;
        for (int i = 0; i < 3; i++) {
            if (pending[i] != null) {
                surfaces[i] = pending[i];
                pending[i] = null;
                FlightModel f = flight[i];
                if (f == null) {
                    flight[i] = new FlightModel(surfaces[i].ball(), surfaces[i].air(), CHECK_STEP_S,
                            FlightModel.DEFAULT_MAX_STEPS);
                } else {
                    f.setBall(surfaces[i].ball());
                    f.setAir(surfaces[i].air());
                }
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

    private long totalLookups() {
        long n = 0;
        for (int i = 0; i < 3; i++) {
            if (surfaces[i] != null) {
                n += surfaces[i].lookupCount();
            }
        }
        return n;
    }

    private long derivTotal() {
        long n = 0;
        for (int i = 0; i < 3; i++) {
            if (flight[i] != null) {
                n += flight[i].derivativeCalls();
            }
        }
        return n;
    }

    private void finishCounts(ShotSolution out) {
        lastLookups = (int) (totalLookups() - lookupBase);
        out.lookups = lastLookups;
        finishTrans();
    }

    private long apTransBase;

    private void finishTrans() {
        lastTranscendental = trans + (int) (aperture.transcendentalCalls - apTransBase);
        lastIntegrals = unc.integrals();
        lastIntegralTranscendental = unc.transcendentalCalls();
    }
}
