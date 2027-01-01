package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The fire gate: one loop's permit for one ball, with every refusal named. {@code FireMachine} turns a permit into one
 * gate turn. <p> Fails closed: a missing, stale, faulted, or non-finite source refuses, and every comparison is written
 * so that NaN refuses. The preset hand shot (MANUAL and HAND_SHOT) skips {@link #hardGates}.
 */
public final class FireGate {
    /** Per-loop facts from {@code ShotStep}, set before {@link #evaluate}. */
    public static final class Context {
        /** {@code ShotRules}' sub-reason, or {@code SUB_NONE}. */
        public int ruleLockSub = FireReasons.SUB_NONE;
        /** The solver aimed with the camera's vector this loop. */
        public boolean cameraAim;
        /** The camera and the pose agree on the aim, or there was nothing to compare. */
        public boolean aimCrossCheckOk = true;
        /** One practice override: the one reason it clears. Never HOLD_FIRE or RULE_LOCK. */
        public FireReason override;
        /** An off-thread check is in use; it refuses when its result is stale or for another shot. */
        public boolean verifyLaneOn;
        public double verifyAgeS;
        public boolean verifyMatches;
        public boolean ringDepthMeasured = FlowerTarget.ringDepthMeasured();

        /** Keeps the ring-depth flag. */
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

    public final Context ctx = new Context();

    private final ShotParams p;
    private final KickerFeed feed;

    private boolean turretOn;
    private double lastWheelRadPerS = Double.NaN;
    private int loopsOk;
    private boolean fired;
    private double lastFireS;
    private int lastFireTargetId = -1;
    private int lastFireTargetKind = ShotTarget.KIND_NONE;
    private BallType lastFirePiece = BallType.UNKNOWN;

    public FireGate(ShotParams params) {
        this.p = params;
        this.feed = new KickerFeed(params);
    }

    public void reset() {
        turretOn = false;
        lastWheelRadPerS = Double.NaN;
        loopsOk = 0;
        fired = false;
        lastFireS = 0.0;
        lastFireTargetId = -1;
        lastFireTargetKind = ShotTarget.KIND_NONE;
        lastFirePiece = BallType.UNKNOWN;
        ctx.clear();
    }

    /** A gate turn was commanded: opens or extends a volley. */
    public void noteFired(double tNowS, ShotTarget target, BallType piece) {
        fired = true;
        lastFireS = tNowS;
        lastFireTargetId = target.id;
        lastFireTargetKind = target.kind;
        lastFirePiece = piece;
    }

    /** A volley at this target is under way and the robot stands still: every ball keeps the first one's aim. */
    public boolean stillVolley(ShotInputs in) {
        return fired && in.tNowS >= lastFireS && in.tNowS - lastFireS <= p.volleyGapS && in.target.id == lastFireTargetId
                && in.target.kind == lastFireTargetKind && in.velocityValid
                && Math.sqrt(in.vxMps * in.vxMps + in.vyMps * in.vyMps) < DriftLead.STILL_MAX_SPEED_MPS
                && Math.abs(in.omegaRadPerS) < DriftLead.STILL_MAX_YAW_RAD_PER_S;
    }

    /** The last gate turn was at most {@code volleyGapS} ago, at the same target and piece. */
    public boolean inVolley(ShotInputs in) {
        return fired && in.tNowS - lastFireS <= p.volleyGapS && in.tNowS >= lastFireS
                && in.target.id == lastFireTargetId && in.target.kind == lastFireTargetKind && in.piece == lastFirePiece;
    }

    /**
     * Evaluates one loop into {@code out} and returns the confidence (0 to 100). {@code minP} is the AUTO task's
     * P(make) floor; NaN or 0 uses {@code autoMinP}.
     */
    public double evaluate(ShotInputs in, ShotSolution s, FireMode mode, double minP, FireReasons out) {
        out.clear();
        out.modeCode = mode.code;
        boolean preset = mode.isPreset();
        boolean lob = in.target.valid && in.target.kind == ShotTarget.KIND_FLOWER_TOP;
        boolean volley = inVolley(in);
        // on a fresh, rising reading the speed at the release counts; the hit chance is flown with that speed too
        s.wheelComingUp = !preset && s.feasible && in.wheelValid && in.wheelAgeS <= p.mechMaxAgeS
                && in.wheelRadPerS > lastWheelRadPerS && in.wheelAtReleaseRadPerS > in.wheelRadPerS
                && Math.abs(in.wheelAtReleaseRadPerS - s.wheelRadPerS) <= p.wheelAtSpeedRel * s.wheelRadPerS;
        lastWheelRadPerS = in.wheelRadPerS;

        // always: the driver's veto and the rule and safety gates
        if (in.holdFire) {
            out.block(FireReason.HOLD_FIRE);
        }
        if (ctx.ruleLockSub != FireReasons.SUB_NONE) {
            out.block(FireReason.RULE_LOCK, ctx.ruleLockSub);
        }
        if (lob && in.piece != BallType.OWN_NECTAR) {
            out.block(FireReason.RULE_LOCK, FireReasons.SUB_LOB_PIECE); // checked here too, in case the rules were not run
        }
        if (in.hiveMidTip) {
            out.block(FireReason.HIVE_TIPPING, ctx.cameraAim ? FireReasons.SUB_TAG_ON_MOVING_CELL : FireReasons.SUB_NONE);
        } else if (in.tipDue && !preset) {
            out.block(FireReason.HIVE_TIPPING, FireReasons.SUB_TIP_DUE); // the driver's preset shot overrides the count
        }
        if (in.ehLost) {
            out.block(FireReason.EH_LOST);
        }
        if (in.gateFault) {
            out.block(FireReason.GATE_FAULT, FireReasons.SUB_FAULT);
        } else if ((in.missingBits & ShotInputs.MISS_GATE) != 0) {
            out.block(FireReason.GATE_FAULT, FireReasons.SUB_UNKNOWN_STATE);
        }
        // an unknown crank phase does not block: the first feed runs with a longer timeout
        if (!in.turretValid) {
            out.block(FireReason.ZERO_INVALID, FireReasons.SUB_MISSING);
        } else if (!in.turretZeroValid) {
            out.block(FireReason.ZERO_INVALID);
        }
        fixTerm(in, preset, out);

        if (!preset) {
            hardGates(in, s, mode, lob, out);
        }

        // overrides
        if (preset && p.handShotIgnoresFix) {
            out.clearReason(FireReason.NO_RECENT_FIX);
        }
        FireReason o = ctx.override;
        if (o != null && o != FireReason.HOLD_FIRE && o != FireReason.RULE_LOCK) {
            out.clearReason(o);
        }

        // confidence: a geometric mean, 0 when a hard gate blocks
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

        // thresholds and hysteresis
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
            // pMake is the lower of the two pieces' checks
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
        loopsOk = out.none() ? loopsOk + 1 : 0;
        out.loopsOk = loopsOk;
        boolean debounced = mode != FireMode.AUTO_SCORE || volley || loopsOk >= Math.max(1, p.autoFireLoops);
        out.permit = out.none() && debounced;
        return conf;
    }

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
            return; // the tags just seen are the fix
        }
        if (in.fixAgeS >= ShotInputs.MISSING_AGE_S) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_MISSING);
        } else if (!(in.fixAgeS <= p.fixMaxAgeS)) {
            out.block(FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE);
        }
    }

    /** 1 up to {@code fixFullAgeS}, then falling to 0 at {@code fixMaxAgeS}. */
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

    /** Every gate beyond the rule and safety gates; not for the preset hand shot. */
    private void hardGates(ShotInputs in, ShotSolution s, FireMode mode, boolean lob, FireReasons out) {
        boolean autoFire = mode == FireMode.AUTO_SCORE || mode == FireMode.AUTO;
        solutionGate(in, s, out);
        wheelGate(in, s, out);
        turretGate(in, s, out);
        hoodGate(in, s, lob, out);
        tiltGate(in, out);
        motionGate(in, out);
        stateGates(in, s, autoFire, out);
        calibrationGate(lob, autoFire, out);
    }

    private void solutionGate(ShotInputs in, ShotSolution s, FireReasons out) {
        if (!s.feasible) {
            int bits = s.noShotBits == 0 ? NoShotReason.NO_TARGET : s.noShotBits;
            out.block(FireReason.NO_SOLUTION, NoShotReason.first(bits));
            if (in.piece == BallType.UNKNOWN) {
                out.block(FireReason.NO_BALL_STAGED, FireReasons.SUB_TYPE_UNKNOWN);
            }
        }
    }

    /** The measured speed, or the one predicted from it at the release; never the setpoint. */
    private void wheelGate(ShotInputs in, ShotSolution s, FireReasons out) {
        if (!in.wheelValid) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_MISSING);
        } else if (!(in.wheelAgeS <= p.mechMaxAgeS)) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_STALE);
        } else if (s.feasible && !s.wheelComingUp && (!(Math.abs(in.wheelRadPerS - s.wheelRadPerS)
                <= p.wheelAtSpeedRel * Math.abs(s.wheelRadPerS)) || !(s.wheelRadPerS > 0.0))) {
            out.block(FireReason.WHEEL_NOT_AT_SPEED);
        }
    }

    private void turretGate(ShotInputs in, ShotSolution s, FireReasons out) {
        if (!in.turretValid) {
            out.block(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_MISSING);
            turretOn = false;
        } else if (!(in.turretAgeS <= p.mechMaxAgeS)) {
            out.block(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_STALE);
            turretOn = false;
        } else if (!s.feasible) {
            turretOn = false;
        } else {
            // The command is the angle needed at the release, so the measured angle is pushed forward by the
            // feedforward rate over the time left.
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
    }

    /** The lob holds the high hard stop, where the stall-release flag is normal. */
    private void hoodGate(ShotInputs in, ShotSolution s, boolean lob, FireReasons out) {
        if (!in.hoodFeedbackValid) {
            out.block(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_MISSING);
        } else if (!(in.hoodAgeS <= p.mechMaxAgeS)) {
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
    }

    private void tiltGate(ShotInputs in, FireReasons out) {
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
    }

    private void motionGate(ShotInputs in, FireReasons out) {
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
    }

    private void stateGates(ShotInputs in, ShotSolution s, boolean autoFire, FireReasons out) {
        if (!in.liftKnown) {
            out.block(FireReason.LIFT_MOVING, FireReasons.SUB_UNKNOWN_STATE);
        } else if (in.liftMoving || !(Math.abs(in.liftSpeedMps) <= p.liftMovingMps)) {
            out.block(FireReason.LIFT_MOVING);
        }
        if (in.liftKnown && !feed.reaches(in.liftM, in.feedFrac)) {
            out.block(FireReason.FEED_SHORT);
        }
        if (!in.ballStaged) {
            out.block(FireReason.NO_BALL_STAGED);
        }
        if (s.feasible) {
            double size = FieldConfig.FIELD_SIZE_M;
            if (!(s.releaseX >= 0.0 && s.releaseX <= size && s.releaseY >= 0.0 && s.releaseY <= size)) {
                out.block(FireReason.OUTSIDE_ENVELOPE, FireReasons.SUB_RELEASE_OUTSIDE);
            }
        }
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
        if (ctx.verifyLaneOn && (!(ctx.verifyAgeS <= p.verifyMaxAgeS) || !ctx.verifyMatches)) {
            out.block(FireReason.VERIFY_STALE, ctx.verifyMatches ? FireReasons.SUB_STALE : FireReasons.SUB_NONE);
        }
    }

    private void calibrationGate(boolean lob, boolean autoFire, FireReasons out) {
        if (autoFire && p.calStage < ShotParams.STAGE_C2) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_STAGE);
        } else if (lob && !ctx.ringDepthMeasured) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_RING_DEPTH);
        } else if (lob && !p.lobBenchPassed) {
            out.block(FireReason.UNCALIBRATED, FireReasons.SUB_LOB_BENCH);
        }
    }

    /** Horizontal speed toward the target's aim point (m/s); 0 without a target. */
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
