package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The fire gate (SHOT-PHYSICS.md 12; ARCHITECTURE.md 9.4; M4-PLAN.md 5): one loop's permit for one ball, with every
 * refusal named. It adapts the skeleton's {@code FireControl} (G16; the skeleton class was removed in M4):
 * the same "first blocking reason is the one the driver sees" idea, now with the full 12.4 list, the geometric-mean
 * confidence of 12.2, and the mode thresholds and hysteresis of 12.3.
 * <ul>
 *   <li><b>Fails closed (S6).</b> Every sensor-fed term refuses when its source is missing (never read, or non-finite
 *       and cleared by {@link ShotInputs#validate}), stale, or faulted; NaN in a solution value refuses too (every
 *       comparison is written so that NaN fails). A silent IMU is never level ({@code TILTED}); an empty rate window
 *       while the IMU is read every loop refuses ({@code ROCKING}).</li>
 *   <li><b>Modes (12.3).</b> AUTO_SCORE: confidence at least {@code autoFireMinConf} and P(make) at least
 *       {@code autoFireMinP} for {@code autoFireLoops} loops in a row; inside a volley P(make) only has to stay at or
 *       above {@code autoFireKeepP}. AIM_ASSIST: the hard gates plus {@code assistMinP}. AUTO: the task's
 *       {@code minP} (or {@code autoMinP}), minus {@code autoKeepDrop} inside a volley. AUTO_SCORE and AUTO refuse with
 *       {@code UNCALIBRATED} / {@code STAGE} under calibration stage C2.</li>
 *   <li><b>The preset hand shot</b> (MANUAL and HAND_SHOT): only {@code RULE_LOCK}, {@code HIVE_TIPPING},
 *       {@code EH_LOST}, {@code GATE_FAULT}, {@code ZERO_INVALID}, and {@code NO_RECENT_FIX} (README A12: no fix, no
 *       shot; {@code handShotIgnoresFix} clears only that one reason), plus {@code HOLD_FIRE}, which always wins.</li>
 *   <li><b>Camera-relative aim (11.4).</b> When the fused pose is untrusted, only camera-relative aim may fire, at
 *       P(make) {@code camAimMinP} or more; with neither a trusted pose nor camera aim the gate refuses
 *       {@code NO_RECENT_FIX} / {@code POSE_UNTRUSTED} (G23).</li>
 *   <li><b>The lob (7.5).</b> Only our own NECTAR at the head ({@code RULE_LOCK} / {@code SUB_LOB_PIECE} otherwise,
 *       POLLEN, an opponent NECTAR, or untyped, in every mode). The one hood exception: aimed at a FLOWER top, the hood is held against its high hard stop
 *       with the stall-release flag set, so the flag does not refuse and the hood is checked against the stop. The lob
 *       refuses {@code UNCALIBRATED} until the ring depth is measured ({@code RING_DEPTH}) and the bench gate is
 *       recorded ({@code LOB_BENCH}) (G8).</li>
 *   <li><b>Overrides clear exactly one reason (12.3, S6)</b> ({@link Context#override}); never {@code HOLD_FIRE} or
 *       {@code RULE_LOCK}.</li>
 * </ul>
 * Compute-only in M4: nothing here writes a gate command (G4); {@code FireMachine} (M5) turns a permit into one gate
 * turn and calls {@link #noteFired}. The turret term compares the turret pushed to release by the solver's feedforward
 * rate (the led track M5's {@code AimMachine} commands, {@code psiC - psiDotFF tau}) with the release-time command; run
 * B flies the measured rate. Pure Java, allocation-free; reads only {@link ShotParams} (G14) and generated
 * constants. One instance per thread.
 */
@PortedFrom("skeleton:logic/shooter/FireControl.java")
public final class FireGate {
    /**
     * The oldest a mechanism sample (turret, hood, wheel observer) may be: one loop at the hard loop limit of
     * ARCHITECTURE.md 5.7 (40 ms), so "older than one loop" refuses [TUNE; handoff: a ShotParams value].
     */
    public static final double MECH_MAX_AGE_S = 0.040;

    /** {@code Shot.MECH_MAX_AGE_S} from the tuning view (M4 handoff), or {@link #MECH_MAX_AGE_S} when unset. */
    private double mechMaxAgeS() {
        return p.mechMaxAgeS > 0.0 ? p.mechMaxAgeS : MECH_MAX_AGE_S;
    }

    /** Per-loop facts the gate cannot see in {@link ShotInputs}; {@code ShotStep} sets them before {@link #evaluate}. */
    public static final class Context {
        /** {@code ShotRules}' answer: a {@code FireReasons.SUB_*} rule sub-reason, or {@code SUB_NONE}. */
        public int ruleLockSub = FireReasons.SUB_NONE;
        /** The solver aimed with the camera-relative vector this loop (11.4). */
        public boolean cameraAim;
        /** The live aim cross-check (11.3) passed, or had nothing to compare. */
        public boolean aimCrossCheckOk = true;
        /** One practice override: the one reason it clears (null for none). */
        public FireReason override;
        /** A verify lane is in use (G18; off on the main-thread check). */
        public boolean verifyLaneOn;
        /** The lane result's age and whether it matches the current solution after the turret push-forward (9.6). */
        public double verifyAgeS;
        public boolean verifyMatches;
        /** The FLOWER ring depth is measured (FlowerTarget.ringDepthMeasured). */
        public boolean ringDepthMeasured = FlowerTarget.ringDepthMeasured();

        /** Back to "nothing special this loop" (the ring-depth flag is kept). */
        public void clear() {
            ruleLockSub = FireReasons.SUB_NONE;
            cameraAim = false;
            aimCrossCheckOk = true;
            override = null;
            verifyLaneOn = false;
            verifyAgeS = 0.0;
            verifyMatches = false;
        }
    }

    /** The per-loop context; fields are set by the caller. */
    public final Context ctx = new Context();

    private final ShotParams p;

    // ---- hysteresis state (12.3)
    private boolean turretOn;
    private int loopsOk;
    private boolean fired;
    private double lastFireS;
    private int lastFireTargetId = -1;
    private int lastFireTargetKind = ShotTarget.KIND_NONE;
    private BallType lastFirePiece = BallType.UNKNOWN;

    /** A gate reading {@code params} (filled in place by {@code ShotStep} every loop). */
    public FireGate(ShotParams params) {
        this.p = params;
    }

    /** A new OpMode: no volley, turret not on target, no loops counted. */
    public void reset() {
        turretOn = false;
        loopsOk = 0;
        fired = false;
        lastFireS = 0.0;
        lastFireTargetId = -1;
        lastFireTargetKind = ShotTarget.KIND_NONE;
        lastFirePiece = BallType.UNKNOWN;
        ctx.clear();
    }

    /** {@code FireMachine} (M5) reports a gate command: it opens or extends a volley (12.3). */
    public void noteFired(double tNowS, ShotTarget target, BallType piece) {
        fired = true;
        lastFireS = tNowS;
        lastFireTargetId = target.id;
        lastFireTargetKind = target.kind;
        lastFirePiece = piece;
    }

    /** True while a volley is open: the last gate command under {@code volleyGapS} ago at the same target and piece. */
    public boolean inVolley(ShotInputs in) {
        return fired && in.tNowS - lastFireS <= p.volleyGapS && in.tNowS >= lastFireS
                && in.target.id == lastFireTargetId && in.target.kind == lastFireTargetKind && in.piece == lastFirePiece;
    }

    /** True when the turret counts as on target (the enter and stay pair; tests). */
    public boolean turretOnTarget() {
        return turretOn;
    }

    /**
     * Evaluates the gate for one loop into {@code out} (cleared first) and returns the confidence (0 to 100).
     *
     * @param minP the AUTO task's minimum P(make) (ignored by the other modes; a non-positive or NaN value uses
     *             {@code autoMinP})
     */
    public double evaluate(ShotInputs in, ShotSolution s, FireMode mode, double minP, FireReasons out) {
        out.clear();
        out.modeCode = mode.code;
        boolean preset = mode.isPreset();
        boolean lob = in.target.valid && in.target.kind == ShotTarget.KIND_FLOWER_TOP;
        boolean volley = inVolley(in);

        // ---- always: the driver's veto and the rule and safety gates (no hysteresis)
        if (in.holdFire) {
            out.block(FireReason.HOLD_FIRE);
        }
        if (ctx.ruleLockSub != FireReasons.SUB_NONE) {
            out.block(FireReason.RULE_LOCK, ctx.ruleLockSub);
        }
        if (lob && in.piece != BallType.OWN_NECTAR) {
            out.block(FireReason.RULE_LOCK, FireReasons.SUB_LOB_PIECE); // 7.5, fail closed here too (not only ShotRules)
        }
        if (in.hiveMidTip) {
            out.block(FireReason.HIVE_TIPPING, ctx.cameraAim ? FireReasons.SUB_TAG_ON_MOVING_CELL : FireReasons.SUB_NONE);
        }
        if (in.ehLost) {
            out.block(FireReason.EH_LOST);
        }
        if (in.gateFault) {
            out.block(FireReason.GATE_FAULT, FireReasons.SUB_FAULT);
        } else if ((in.missingBits & ShotInputs.MISS_GATE) != 0) {
            out.block(FireReason.GATE_FAULT, FireReasons.SUB_UNKNOWN_STATE); // non-finite gate data: fail closed (G24)
        }
        // an unknown crank phase (an app restart) is no block: the first feed runs with the longer first timeout and
        // its S2 edge sets the phase (ARCHITECTURE.md 10.3; M5 review fix, docs/m5/M5-REPORT.md "Review fixes")
        if (!in.turretValid) {
            out.block(FireReason.ZERO_INVALID, FireReasons.SUB_MISSING);
        } else if (!in.turretZeroValid) {
            out.block(FireReason.ZERO_INVALID);
        }
        fixTerm(in, preset, out);

        if (!preset) {
            hardGates(in, s, mode, lob, out);
        }

        // ---- overrides: each clears exactly its one named reason (never the veto or a rule)
        if (preset && p.handShotIgnoresFix) {
            out.clearReason(FireReason.NO_RECENT_FIX);
        }
        FireReason o = ctx.override;
        if (o != null && o != FireReason.HOLD_FIRE && o != FireReason.RULE_LOCK) {
            out.clearReason(o);
        }

        // ---- confidence (12.2): a geometric mean, 0 when any hard gate blocks
        double qFix = qFix(in);
        double qPose = (in.poseTrusted || ctx.cameraAim) && ctx.aimCrossCheckOk ? 1.0 : p.qPoseDegraded;
        out.qFix = qFix;
        out.qPose = qPose;
        boolean hardPass = out.none();
        double pMake = preset ? 1.0 : s.pMake;
        out.pMake = preset ? 0.0 : s.pMake;
        double conf = 0.0;
        if (hardPass) {
            double prod = pMake * qFix * qPose;
            conf = prod > 0.0 ? 100.0 * StrictMath.cbrt(prod) : 0.0;
            if (!(conf >= 0.0)) {
                conf = 0.0;
            }
        }
        out.confidence = conf;

        // ---- thresholds and hysteresis (12.3)
        out.inVolley = volley;
        if (preset) {
            out.minP = 0.0;
            loopsOk = 0;
            out.permit = out.none();
            out.loopsOk = 0;
            return conf;
        }
        double threshold;
        switch (mode) {
            case AUTO_SCORE:
                threshold = volley ? p.autoFireKeepP : p.autoFireMinP;
                break;
            case AIM_ASSIST:
                threshold = p.assistMinP;
                break;
            default: { // AUTO
                double base = minP > 0.0 && minP <= 1.0 ? minP : p.autoMinP;
                threshold = volley ? base - p.autoKeepDrop : base;
                break;
            }
        }
        if (ctx.cameraAim && !in.poseTrusted) {
            threshold = Math.max(threshold, p.camAimMinP);
        }
        out.minP = threshold;
        if (in.piece == BallType.UNKNOWN && s.piece == BallType.UNKNOWN && s.feasible) {
            // 9.9: an untyped head fires only when both piece checks pass (pMake is the lower of the two)
            if (!(s.pMake >= threshold)) {
                out.block(FireReason.NO_BALL_STAGED, FireReasons.SUB_TYPE_UNKNOWN);
            }
        } else if (hardPass && !(s.pMake >= threshold)) {
            out.block(FireReason.MISS_TOO_BIG);
        }
        if (mode == FireMode.AUTO_SCORE && hardPass && !volley && !(conf >= p.autoFireMinConf)) {
            out.block(FireReason.MISS_TOO_BIG);
        }
        if (o == FireReason.MISS_TOO_BIG) {
            out.clearReason(FireReason.MISS_TOO_BIG);
        }
        if (out.none()) {
            loopsOk++;
        } else {
            loopsOk = 0;
        }
        out.loopsOk = loopsOk;
        boolean debounced = mode != FireMode.AUTO_SCORE || volley || loopsOk >= Math.max(1, p.autoFireLoops);
        out.permit = out.none() && debounced;
        return conf;
    }

    /** NO_RECENT_FIX (user decision 13, A12) and its POSE_UNTRUSTED sub-reason (G23). */
    private void fixTerm(ShotInputs in, boolean preset, FireReasons out) {
        boolean camFresh = ctx.cameraAim && in.cellTagsVisible && in.camAgeS <= p.camAimMaxAgeS;
        if (!preset && ctx.cameraAim && !camFresh) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE);
            return;
        }
        if (!preset && !camFresh && (!in.poseValid || !in.poseTrusted || in.headingSuspect)) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED);
            return;
        }
        if (camFresh) {
            return; // the tags just seen are the fix (11.4)
        }
        if (in.fixAgeS >= ShotInputs.MISSING_AGE_S) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_MISSING);
        } else if (!(in.fixAgeS <= p.fixMaxAgeS)) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE);
        }
    }

    /** qFix (12.2): 1 up to {@code fixFullAgeS}, falling linearly to 0 at {@code fixMaxAgeS}; camera aim uses its age. */
    private double qFix(ShotInputs in) {
        double age = ctx.cameraAim && in.cellTagsVisible ? in.camAgeS : in.fixAgeS;
        if (!(age >= 0.0) || age >= p.fixMaxAgeS) {
            return 0.0;
        }
        if (age <= p.fixFullAgeS) {
            return 1.0;
        }
        double span = p.fixMaxAgeS - p.fixFullAgeS;
        return span > 0.0 ? (p.fixMaxAgeS - age) / span : 0.0;
    }

    /** Every hard gate of 12.4 beyond the rule and safety gates (not for the preset hand shot). */
    private void hardGates(ShotInputs in, ShotSolution s, FireMode mode, boolean lob, FireReasons out) {
        boolean autoFire = mode == FireMode.AUTO_SCORE || mode == FireMode.AUTO;

        // solution
        if (!s.feasible) {
            int bits = s.noShotBits == 0 ? NoShotReason.NO_TARGET : s.noShotBits;
            out.block(FireReason.NO_SOLUTION, NoShotReason.first(bits));
            if (in.piece == BallType.UNKNOWN) {
                out.block(FireReason.NO_BALL_STAGED, FireReasons.SUB_TYPE_UNKNOWN);
            }
        }

        // wheel: the observer, never the setpoint (5.4)
        if (!in.wheelValid) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_MISSING);
        } else if (!(in.wheelAgeS <= mechMaxAgeS())) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_STALE);
        } else if (s.feasible && (!(Math.abs(in.wheelRadPerS - s.wheelRadPerS)
                <= p.wheelAtSpeedRel * Math.abs(s.wheelRadPerS)) || !(s.wheelRadPerS > 0.0))) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED);
        }

        // turret: on target with the enter / stay pair, and the needed rate (10.3)
        if (!in.turretValid) {
            out.block(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_MISSING);
            turretOn = false;
        } else if (!(in.turretAgeS <= mechMaxAgeS())) {
            out.block(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_STALE);
            turretOn = false;
        } else if (!s.feasible) {
            turretOn = false; // nothing to be on (NO_SOLUTION says why)
        } else {
            // The solver's command is the angle needed AT RELEASE; the measured turret is pushed forward to release by
            // its rate over tau, as run B flies it (9.6; M4 review fix: comparing the turret now refused every turning
            // shot whose turret was on its led track). M5's AimMachine commands psiC - psiDotFF * tau, so a turret on
            // its track reaches psiC at release. NaN (a missing release time or rate) refuses.
            double tau = s.releaseTimeS - in.tNowS;
            double err = Math.abs(in.turretRad + s.turretRateRadPerS * tau - s.turretRad);
            double limit = turretOn ? p.turretOnStayRad : p.turretOnEnterRad;
            turretOn = err <= limit;
            if (!turretOn) {
                out.block(FireReason.TURRET_OFF_TARGET);
            } else if (!(Math.abs(s.turretRateRadPerS)
                    <= p.sotmMaxTurretRateFrac * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S)) {
                out.block(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_TURRET_RATE);
            }
        }
        if (s.feasible && !(QbConfig.Turret.SOFT_LIMIT_RAD - Math.abs(s.turretRad) >= p.turretClampMarginRad)) {
            out.block(FireReason.TURRET_CLAMPED);
        }

        // hood: Axon feedback; the lob holds the high hard stop with the stall-release flag (7.5)
        if (!in.hoodFeedbackValid) {
            out.block(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_MISSING);
        } else if (!(in.hoodAgeS <= mechMaxAgeS())) {
            out.block(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_STALE);
        } else if (lob) {
            if (!(Math.abs(in.hoodRad - QbConfig.Hood.STOP_HIGH_RAD) <= p.hoodOnRad)) {
                out.block(FireReason.HOOD_OFF_TARGET);
            }
        } else if (in.hoodStallRelease) {
            out.block(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_STALL_RELEASE);
        } else if (s.feasible && !(Math.abs(in.hoodRad - s.hoodRad) <= p.hoodOnRad)) {
            out.block(FireReason.HOOD_OFF_TARGET);
        }

        // IMU tilt (S1) and rocking (S2): fail closed
        if (!in.imuValid) {
            out.block(FireReason.TILTED, FireReasons.SUB_MISSING);
        } else if (in.tiltUnknown) {
            out.block(FireReason.TILTED, FireReasons.SUB_TILT_UNKNOWN);
        } else if (!(in.imuReadPeriodS > 0.0) || !(in.imuAgeS <= p.imuStaleFactor * in.imuReadPeriodS)) {
            out.block(FireReason.TILTED, FireReasons.SUB_STALE);
        } else if (!(Math.abs(in.pitchRad) <= p.tiltFireMaxRad) || !(Math.abs(in.rollRad) <= p.tiltFireMaxRad)) {
            out.block(FireReason.TILTED);
        }
        if (in.imuValid && in.imuFast) {
            if (!in.tiltRateWindowFull) {
                out.block(FireReason.ROCKING, FireReasons.SUB_SHORT_HISTORY);
            } else if (!(in.tiltRateRadPerS <= p.rockingMaxRadPerS)) {
                out.block(FireReason.ROCKING);
            }
        }

        // robot motion (10.3)
        if (!in.velocityValid) {
            out.block(FireReason.TOO_FAST, FireReasons.SUB_MISSING);
        } else {
            double speed = Math.sqrt(in.vxMps * in.vxMps + in.vyMps * in.vyMps);
            double radial = radialSpeed(in);
            if (!(speed <= p.sotmMaxSpeedMps)) {
                out.block(FireReason.TOO_FAST);
            } else if (!(Math.abs(radial) <= p.sotmMaxRadialMps)) {
                out.block(FireReason.TOO_FAST, FireReasons.SUB_RADIAL);
            }
            if (!(Math.abs(in.omegaRadPerS) <= p.sotmMaxYawRadPerS)) {
                out.block(FireReason.TURNING_TOO_FAST);
            }
            if (!(Math.sqrt(in.axMps2 * in.axMps2 + in.ayMps2 * in.ayMps2) <= p.sotmMaxAccelMps2)) {
                out.block(FireReason.ACCEL_TOO_HIGH);
            }
        }

        // lift: LiftMachine (M5) and the encoder; unknown refuses (G4)
        if (!in.liftKnown) {
            out.block(FireReason.LIFT_MOVING, FireReasons.SUB_UNKNOWN_STATE);
        } else if (in.liftMoving || !(Math.abs(in.liftSpeedMps) <= p.liftMovingMps)) {
            out.block(FireReason.LIFT_MOVING);
        }

        // ball at the gate (S2)
        if (!in.ballStaged) {
            out.block(FireReason.NO_BALL_STAGED);
        }

        // envelope: the release point inside the field
        if (s.feasible) {
            double size = FieldConfig.FIELD_SIZE_M;
            if (!(s.releaseX >= 0.0 && s.releaseX <= size && s.releaseY >= 0.0 && s.releaseY <= size)) {
                out.block(FireReason.OUTSIDE_ENVELOPE, FireReasons.SUB_RELEASE_OUTSIDE);
            }
        }

        // loop and power health
        if (in.loopOverrun) {
            out.block(FireReason.LOOP_OVERRUN);
        }
        if (!in.batteryValid) {
            out.block(FireReason.LOW_BATTERY, FireReasons.SUB_MISSING);
        } else if (!(in.batteryV >= p.lowBatteryV)) {
            out.block(FireReason.LOW_BATTERY);
        }
        if (autoFire && in.surfaceRebuilding) {
            out.block(FireReason.SURFACE_REBUILDING);
        }

        // verify lane (G18): only a stale or mismatched lane result refuses
        if (ctx.verifyLaneOn && (!(ctx.verifyAgeS <= p.verifyMaxAgeS) || !ctx.verifyMatches)) {
            out.block(FireReason.VERIFY_STALE, ctx.verifyMatches ? FireReasons.SUB_STALE : FireReasons.SUB_NONE);
        }

        // calibration (12.3, G2, G8)
        if (autoFire && p.calStage < QbTuning.Shot.STAGE_C2) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_STAGE);
        } else if (lob && !ctx.ringDepthMeasured) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_RING_DEPTH);
        } else if (lob && !p.lobBenchPassed) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_LOB_BENCH);
        }
    }

    /** Speed toward (+) or away from (-) the target's aim point, horizontal (m/s); 0 without a target. */
    static double radialSpeed(ShotInputs in) {
        if (!in.target.valid || !in.poseValid) {
            return 0.0;
        }
        double dx = in.target.aim.x - in.xM;
        double dy = in.target.aim.y - in.yM;
        double r = Math.sqrt(dx * dx + dy * dy);
        if (!(r > 1e-6)) {
            return 0.0;
        }
        return (in.vxMps * dx + in.vyMps * dy) / r;
    }
}
