package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

public class FireGateTest {
    static final double DEG = Math.PI / 180.0;

    /** At calibration stage C2, so AUTO_SCORE and AUTO are allowed. */
    static ShotParams params() {
        ShotParams p = ShotFixtures.freshParams();
        p.calStage = 2;
        return p;
    }

    /** Healthy and still, aimed at our audience-up CELL. */
    static ShotInputs healthy() {
        ShotInputs in = new ShotInputs();
        HiveModel hive = new HiveModel();
        hive.assume(TagMap.HIVE_RED, true);
        hive.target(Alliance.RED, 0L, in.target);
        in.poseValid = true;
        in.poseTrusted = true;
        in.xM = 1.5;
        in.yM = 0.5;
        in.velocityValid = true;
        in.fixAgeS = 0.1;
        in.turretValid = true;
        in.turretZeroValid = true;
        in.turretAgeS = 0.0;
        in.turretRad = 0.2;
        in.hoodFeedbackValid = true;
        in.hoodAgeS = 0.0;
        in.hoodRad = 55 * DEG;
        in.wheelValid = true;
        in.wheelAgeS = 0.0;
        in.wheelRadPerS = 250.0;
        in.wheelAtReleaseRadPerS = 250.0;
        in.liftKnown = true;
        in.liftM = QbConfig.Lift.SOFT_LOW_M;
        in.piece = BallType.POLLEN;
        in.ballStaged = true;
        in.gateKnown = true;
        in.imuValid = true;
        in.imuReadPeriodS = 0.02;
        in.imuAgeS = 0.0;
        in.tiltRateWindowFull = true;
        in.readToWriteS = 0.015;
        in.pwmFrameS = 0.02;
        in.batteryValid = true;
        in.batteryV = 12.5;
        in.opModeKindCode = 4; // neither AUTO nor TELEOP: no match clock
        in.tNowS = 10.0;
        return in;
    }

    /** A verified solution that matches the healthy mechanisms. */
    static ShotSolution solution(ShotInputs in) {
        ShotSolution s = new ShotSolution();
        s.feasible = true;
        s.verified = true;
        s.converged = true;
        s.piece = in.piece;
        s.wheelRadPerS = in.wheelRadPerS;
        s.turretRad = in.turretRad;
        s.hoodRad = in.hoodRad;
        s.releaseX = in.xM;
        s.releaseY = in.yM;
        s.releaseTimeS = in.tNowS;
        s.pMake = 0.95;
        return s;
    }

    /** Evaluates once in a mode with a fresh gate. */
    static FireReasons eval(ShotParams p, ShotInputs in, ShotSolution s, FireMode mode) {
        FireGate g = new FireGate(p);
        FireReasons out = new FireReasons();
        g.evaluate(in, s, mode, Double.NaN, out);
        return out;
    }

    /** Asserts that {@code r} is the only blocking reason, with sub-reason {@code sub}. */
    static void assertOnly(FireReasons out, FireReason r, int sub) {
        assertTrue(r + " should block", out.isBlocked(r));
        assertEquals(r + " alone (first " + out.first() + ")", 1, out.count());
        assertEquals(r + " sub", sub, out.subOf(r));
        assertEquals(r, out.first());
        assertFalse(out.permit);
    }

    @Test
    public void aRisingWheelCountsAtTheReleaseSpeed() {
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        FireGate g = new FireGate(params());
        FireReasons out = new FireReasons();
        in.wheelRadPerS = 0.93 * s.wheelRadPerS;
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue("no earlier reading: not known to rise", out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        in.wheelRadPerS = 0.96 * s.wheelRadPerS;
        in.wheelAtReleaseRadPerS = 0.99 * s.wheelRadPerS;
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(s.wheelComingUp);
        assertFalse(out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out); // the reading did not rise
        assertTrue(out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        in.wheelRadPerS = 0.97 * s.wheelRadPerS;
        in.wheelAtReleaseRadPerS = 0.975 * s.wheelRadPerS; // still short at the release
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        in.wheelRadPerS = 0.975 * s.wheelRadPerS;
        in.wheelAtReleaseRadPerS = 0.995 * s.wheelRadPerS;
        in.wheelAgeS = 1.0;
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue("a stale reading", out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
    }

    @Test
    public void healthyPermitsInAimAssist() {
        ShotParams p = params();
        ShotInputs in = healthy();
        FireReasons out = eval(p, in, solution(in), FireMode.AIM_ASSIST);
        assertTrue("blocked by " + out.first(), out.none());
        assertTrue(out.permit);
        // confidence = 100 cbrt(p qFix qPose) = 100 cbrt(0.95)
        assertEquals(100.0 * Math.cbrt(0.95), out.confidence, 1e-9);
    }

    interface Spoil {
        void apply(ShotParams p, ShotInputs in, ShotSolution s, FireGate.Context ctx);
    }

    private static void checkAlone(FireReason r, int sub, FireMode mode, Spoil spoil) {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        FireGate g = new FireGate(p);
        spoil.apply(p, in, s, g.ctx);
        FireReasons out = new FireReasons();
        double conf = g.evaluate(in, s, mode, Double.NaN, out);
        assertOnly(out, r, sub);
        if (r != FireReason.MISS_TOO_BIG && r != FireReason.NO_BALL_STAGED) {
            assertEquals("a hard gate zeroes the confidence", 0.0, conf, 0.0);
        }
    }

    @Test
    public void everyReasonAloneBlocksWithItsSubReason() {
        FireMode a = FireMode.AIM_ASSIST;
        checkAlone(FireReason.NO_SOLUTION, NoShotReason.OUT_OF_RANGE_FAR, a, (p, in, s, c) -> {
            s.feasible = false;
            s.noShotBits = NoShotReason.OUT_OF_RANGE_FAR | NoShotReason.DESCENT;
        });
        checkAlone(FireReason.MISS_TOO_BIG, FireReasons.SUB_NONE, a, (p, in, s, c) -> s.pMake = 0.3);
        checkAlone(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.wheelRadPerS *= 0.9);
        checkAlone(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.turretRad += 1.2 * DEG);
        checkAlone(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_TURRET_RATE, a,
                (p, in, s, c) -> s.turretRateRadPerS = 0.9 * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S);
        checkAlone(FireReason.TILTED, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.pitchRad = 8 * DEG);
        checkAlone(FireReason.ROCKING, FireReasons.SUB_NONE, a, (p, in, s, c) -> {
            in.imuFast = true;
            in.tiltRateRadPerS = 1.0;
        });
        checkAlone(FireReason.TURRET_CLAMPED, FireReasons.SUB_NONE, a, (p, in, s, c) -> {
            in.turretRad = QbConfig.Turret.SOFT_LIMIT_RAD - 1 * DEG;
            s.turretRad = in.turretRad;
        });
        checkAlone(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.hoodRad += 1.5 * DEG);
        checkAlone(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_STALL_RELEASE, a,
                (p, in, s, c) -> in.hoodStallRelease = true);
        checkAlone(FireReason.ZERO_INVALID, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.turretZeroValid = false);
        checkAlone(FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE, a, (p, in, s, c) -> in.fixAgeS = 5.0);
        checkAlone(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, a,
                (p, in, s, c) -> in.poseTrusted = false);
        checkAlone(FireReason.TOO_FAST, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.vxMps = 1.0);
        checkAlone(FireReason.TOO_FAST, FireReasons.SUB_RADIAL, a, (p, in, s, c) -> {
            // 0.7 m/s toward the aim: over the radial limit, under the speed limit
            double dx = in.target.aim.x - in.xM;
            double dy = in.target.aim.y - in.yM;
            double r = Math.hypot(dx, dy);
            in.vxMps = 0.7 * dx / r;
            in.vyMps = 0.7 * dy / r;
        });
        checkAlone(FireReason.TURNING_TOO_FAST, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.omegaRadPerS = 2.0);
        checkAlone(FireReason.ACCEL_TOO_HIGH, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.axMps2 = 2.0);
        checkAlone(FireReason.LIFT_MOVING, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.liftMoving = true);
        checkAlone(FireReason.NO_BALL_STAGED, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.ballStaged = false);
        checkAlone(FireReason.HIVE_TIPPING, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.hiveMidTip = true);
        checkAlone(FireReason.HIVE_TIPPING, FireReasons.SUB_TIP_DUE, a, (p, in, s, c) -> in.tipDue = true);
        checkAlone(FireReason.OUTSIDE_ENVELOPE, FireReasons.SUB_RELEASE_OUTSIDE, a, (p, in, s, c) -> s.releaseX = -0.3);
        checkAlone(FireReason.LOOP_OVERRUN, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.loopOverrun = true);
        checkAlone(FireReason.SURFACE_REBUILDING, FireReasons.SUB_NONE, FireMode.AUTO,
                (p, in, s, c) -> in.surfaceRebuilding = true);
        checkAlone(FireReason.EH_LOST, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.ehLost = true);
        checkAlone(FireReason.GATE_FAULT, FireReasons.SUB_FAULT, a, (p, in, s, c) -> in.gateFault = true);
        checkAlone(FireReason.LOW_BATTERY, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.batteryV = 10.0);
        checkAlone(FireReason.HOLD_FIRE, FireReasons.SUB_NONE, a, (p, in, s, c) -> in.holdFire = true);
        checkAlone(FireReason.RULE_LOCK, FireReasons.SUB_G417, a, (p, in, s, c) -> c.ruleLockSub = FireReasons.SUB_G417);
        checkAlone(FireReason.VERIFY_STALE, FireReasons.SUB_STALE, a, (p, in, s, c) -> {
            c.verifyLaneOn = true;
            c.verifyMatches = true;
            c.verifyAgeS = 0.10;
        });
        checkAlone(FireReason.UNCALIBRATED, FireReasons.SUB_STAGE, FireMode.AUTO, (p, in, s, c) -> p.calStage = 1);
        checkAlone(FireReason.FEED_SHORT, FireReasons.SUB_NONE, a, (p, in, s, c) -> {
            in.liftM = QbConfig.Lift.SOFT_HIGH_M;
            in.feedFrac = 0.67;
        });
    }

    /** The same battery with the lift down still fires: a score request lowers the lift, so this block ends. */
    @Test
    public void aSagWithTheLiftUpWaitsForTheLift() {
        ShotParams p = params();
        p.feedRaisedMps = 1.5;
        ShotInputs in = healthy();
        in.liftM = QbConfig.Lift.SOFT_HIGH_M;
        in.feedFrac = 0.9;
        in.batteryV = 11.7;
        assertOnly(eval(p, in, solution(in), FireMode.AIM_ASSIST), FireReason.FEED_SHORT, FireReasons.SUB_NONE);
        in.liftM = QbConfig.Lift.SOFT_LOW_M;
        assertTrue(eval(p, in, solution(in), FireMode.AIM_ASSIST).permit);
    }

    @Test
    public void holdFireAlwaysWinsAndCannotBeOverridden() {
        ShotParams p = params();
        ShotInputs in = healthy();
        in.holdFire = true;
        FireGate g = new FireGate(p);
        g.ctx.override = FireReason.HOLD_FIRE;
        FireReasons out = new FireReasons();
        for (FireMode m : FireMode.values()) {
            g.evaluate(in, solution(in), m, Double.NaN, out);
            assertTrue(m.name(), out.isBlocked(FireReason.HOLD_FIRE));
            assertFalse(out.permit);
        }
    }

    @Test
    public void modeThresholds() {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        s.pMake = 0.49;
        assertTrue(eval(p, in, s, FireMode.AIM_ASSIST).isBlocked(FireReason.MISS_TOO_BIG));
        s.pMake = 0.51;
        assertTrue(eval(p, in, s, FireMode.AIM_ASSIST).none());
        s.pMake = 0.74;
        assertTrue(eval(p, in, s, FireMode.AUTO).isBlocked(FireReason.MISS_TOO_BIG));
        s.pMake = 0.76;
        assertTrue(eval(p, in, s, FireMode.AUTO).none());
        FireGate g = new FireGate(p);
        FireReasons out = new FireReasons();
        g.evaluate(in, s, FireMode.AUTO, 0.9, out);
        assertTrue(out.isBlocked(FireReason.MISS_TOO_BIG));
        assertEquals(0.9, out.minP, 0.0);
        s.pMake = 0.69;
        assertTrue(eval(p, in, s, FireMode.AUTO_SCORE).isBlocked(FireReason.MISS_TOO_BIG));
        s.pMake = 0.82;
        g = new FireGate(p);
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(out.none());
        assertFalse("debounced: one loop is not enough", out.permit);
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(out.permit);
        // a stale fix lowers the confidence and blocks AUTO_SCORE
        in.fixAgeS = 1.3; // qFix = (1.5 - 1.3) / 1.0 = 0.2
        g = new FireGate(p);
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.MISS_TOO_BIG));
        assertTrue(out.confidence < 85.0);
        assertEquals(85.0, p.autoFireMinConf, 0.0);
        assertEquals(0.70, p.autoFireMinP, 0.0);
        assertEquals(0.65, p.autoFireKeepP, 0.0);
        assertEquals(0.50, p.assistMinP, 0.0);
        assertEquals(0.75, p.autoMinP, 0.0);
    }

    @Test
    public void volleyHysteresisKeepsFiringAtTheKeepLevel() {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        FireGate g = new FireGate(p);
        FireReasons out = new FireReasons();
        s.pMake = 0.67; // between keep 0.65 and min 0.70
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertFalse(out.permit);
        g.noteFired(in.tNowS, in.target, in.piece);
        in.tNowS += 0.2;
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertTrue(out.inVolley);
        assertTrue(out.permit);
        // the volley ends after the gap
        in.tNowS += 1.0;
        g.evaluate(in, s, FireMode.AUTO_SCORE, Double.NaN, out);
        assertFalse(out.inVolley);
        assertFalse(out.permit);
    }

    @Test
    public void turretEnterAndStayBand() {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        FireGate g = new FireGate(p);
        FireReasons out = new FireReasons();
        in.turretRad = s.turretRad + 1.2 * DEG; // outside the 1.0 enter band
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.TURRET_OFF_TARGET));
        in.turretRad = s.turretRad + 0.9 * DEG; // enters
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertFalse(out.isBlocked(FireReason.TURRET_OFF_TARGET));
        in.turretRad = s.turretRad + 1.4 * DEG; // stays (1.5 band)
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertFalse(out.isBlocked(FireReason.TURRET_OFF_TARGET));
        in.turretRad = s.turretRad + 1.6 * DEG; // leaves
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.TURRET_OFF_TARGET));
    }

    @Test
    public void uncalibratedBeforeC2ForAutoScoreAndAutoOnly() {
        ShotParams p = ShotFixtures.freshParams();
        assertEquals(0, p.calStage);
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        assertOnly(eval(p, in, s, FireMode.AUTO_SCORE), FireReason.UNCALIBRATED, FireReasons.SUB_STAGE);
        assertOnly(eval(p, in, s, FireMode.AUTO), FireReason.UNCALIBRATED, FireReasons.SUB_STAGE);
        assertTrue(eval(p, in, s, FireMode.AIM_ASSIST).none());
        assertTrue(eval(p, in, s, FireMode.MANUAL).none());
    }

    @Test
    public void handShotGatesOnlyItsListAndNeedsAFix() {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = new ShotSolution(); // the preset shot has no solution
        // everything the hand shot does not check is broken
        in.wheelRadPerS = 0.0;
        in.ballStaged = false;
        in.pitchRad = 10 * DEG;
        in.batteryV = 9.0;
        in.vxMps = 2.0;
        for (FireMode m : new FireMode[]{FireMode.HAND_SHOT, FireMode.MANUAL}) {
            assertTrue(m.name(), eval(p, in, s, m).permit);
        }
        // its listed gates
        FireMode h = FireMode.HAND_SHOT;
        ShotInputs a = healthy();
        a.fixAgeS = 9.0;
        assertOnly(eval(p, a, s, h), FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE);
        a = healthy();
        a.hiveMidTip = true;
        assertOnly(eval(p, a, s, h), FireReason.HIVE_TIPPING, FireReasons.SUB_NONE);
        a = healthy();
        a.ehLost = true;
        assertOnly(eval(p, a, s, h), FireReason.EH_LOST, FireReasons.SUB_NONE);
        a = healthy();
        a.gateFault = true;
        assertOnly(eval(p, a, s, h), FireReason.GATE_FAULT, FireReasons.SUB_FAULT);
        // an unknown crank phase is no block: the first feed's S2 edge sets it
        a = healthy();
        a.gateKnown = false;
        assertTrue(eval(p, a, s, h).permit);
        a = healthy();
        a.turretZeroValid = false;
        assertOnly(eval(p, a, s, h), FireReason.ZERO_INVALID, FireReasons.SUB_NONE);
        FireGate g = new FireGate(p);
        g.ctx.ruleLockSub = FireReasons.SUB_G404;
        FireReasons out = new FireReasons();
        g.evaluate(healthy(), s, h, Double.NaN, out);
        assertOnly(out, FireReason.RULE_LOCK, FireReasons.SUB_G404);
        // the fix exemption is off by default and clears only NO_RECENT_FIX
        assertFalse(p.handShotIgnoresFix);
        p.handShotIgnoresFix = true;
        a = healthy();
        a.fixAgeS = 9.0;
        assertTrue(eval(p, a, s, h).permit);
    }

    @Test
    public void unknownBallOnlyWhenBothPieceChecksPass() {
        ShotParams p = params();
        ShotInputs in = healthy();
        in.piece = BallType.UNKNOWN;
        ShotSolution s = solution(in);
        s.piece = BallType.UNKNOWN;
        s.pMake = 0.6; // the lower of the two pieces' P(make)
        assertTrue(eval(p, in, s, FireMode.AIM_ASSIST).none());
        assertOnly(eval(p, in, s, FireMode.AUTO), FireReason.NO_BALL_STAGED, FireReasons.SUB_TYPE_UNKNOWN);
        s.pMake = 0.9;
        assertTrue(eval(p, in, s, FireMode.AUTO).none());
    }

    @Test
    public void lobHoodExceptionAtTheHighStop() {
        ShotParams p = params();
        p.lobBenchPassed = true;
        ShotInputs in = healthy();
        FlowerTarget.target(FlowerTarget.RED_WALL, p, in.target);
        in.piece = BallType.OWN_NECTAR;
        in.hoodRad = QbConfig.Hood.STOP_HIGH_RAD;
        in.hoodStallRelease = true; // held against the stop: the flag does not refuse the lob
        ShotSolution s = solution(in);
        s.hoodRad = QbConfig.Hood.SOFT_HIGH_RAD; // the command clamps to the soft range; the stop is what counts
        FireGate g = new FireGate(p);
        g.ctx.ringDepthMeasured = true;
        FireReasons out = new FireReasons();
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertFalse("blocked by " + out.first(), out.isBlocked(FireReason.HOOD_OFF_TARGET));
        assertTrue(out.none());
        // off the stop: refused
        in.hoodRad = QbConfig.Hood.STOP_HIGH_RAD - 2 * DEG;
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertOnly(out, FireReason.HOOD_OFF_TARGET, FireReasons.SUB_NONE);
        // uncalibrated until the ring depth is measured and the bench gate recorded
        in.hoodRad = QbConfig.Hood.STOP_HIGH_RAD;
        g.ctx.ringDepthMeasured = false;
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertOnly(out, FireReason.UNCALIBRATED, FireReasons.SUB_RING_DEPTH);
        g.ctx.ringDepthMeasured = true;
        p.lobBenchPassed = false;
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertOnly(out, FireReason.UNCALIBRATED, FireReasons.SUB_LOB_BENCH);
    }

    @Test
    public void theLobRefusesEveryHeadButOurOwnNectar() {
        ShotParams p = params();
        p.lobBenchPassed = true;
        for (BallType b : new BallType[] {BallType.POLLEN, BallType.OPPONENT_NECTAR, BallType.UNKNOWN}) {
            ShotInputs in = healthy();
            FlowerTarget.target(FlowerTarget.RED_WALL, p, in.target);
            in.piece = b;
            in.hoodRad = QbConfig.Hood.STOP_HIGH_RAD;
            in.hoodStallRelease = true;
            ShotSolution s = solution(in);
            for (FireMode m : new FireMode[] {FireMode.AIM_ASSIST, FireMode.MANUAL}) {
                FireGate g = new FireGate(p);
                g.ctx.ringDepthMeasured = true;
                FireReasons out = new FireReasons();
                g.evaluate(in, s, m, Double.NaN, out);
                assertTrue(b + " " + m, out.isBlocked(FireReason.RULE_LOCK));
                assertEquals(FireReasons.SUB_LOB_PIECE, out.subOf(FireReason.RULE_LOCK));
                assertFalse(out.permit);
                // and no override clears it
                g.ctx.override = FireReason.RULE_LOCK;
                g.evaluate(in, s, m, Double.NaN, out);
                assertFalse(out.permit);
            }
        }
    }

    @Test
    public void aTurningTurretOnItsLedTrackIsOnTarget() {
        ShotParams p = params();
        ShotInputs in = healthy();
        ShotSolution s = solution(in);
        double tau = 0.14;
        double rate = -50 * DEG; // a 50 deg/s chassis turn: the turret counter-turns
        s.releaseTimeS = in.tNowS + tau;
        s.turretRateRadPerS = rate;
        s.turretRad = 0.3; // the angle needed at release
        // the turret is led by the feedforward: 7 deg short of the command now
        in.turretRad = s.turretRad - rate * tau;
        in.turretRateRadPerS = rate;
        FireReasons out = eval(p, in, s, FireMode.AIM_ASSIST);
        assertFalse("blocked by " + out.first(), out.isBlocked(FireReason.TURRET_OFF_TARGET));
        // a turret sitting on the release-time command now would be past it at release: refused
        in.turretRad = s.turretRad;
        out = eval(p, in, s, FireMode.AIM_ASSIST);
        assertTrue(out.isBlocked(FireReason.TURRET_OFF_TARGET));
        // a missing release time refuses (NaN fails closed)
        in.turretRad = s.turretRad - rate * tau;
        s.releaseTimeS = Double.NaN;
        out = eval(p, in, s, FireMode.AIM_ASSIST);
        assertTrue(out.isBlocked(FireReason.TURRET_OFF_TARGET));
    }

    @Test
    public void cameraAimNeedsItsHigherP() {
        ShotParams p = params();
        ShotInputs in = healthy();
        in.poseTrusted = false;
        in.cellTagsVisible = true;
        in.camAgeS = 0.05;
        ShotSolution s = solution(in);
        s.pMake = 0.85;
        FireGate g = new FireGate(p);
        g.ctx.cameraAim = true;
        FireReasons out = new FireReasons();
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertOnly(out, FireReason.MISS_TOO_BIG, FireReasons.SUB_NONE);
        assertEquals(0.90, out.minP, 0.0);
        s.pMake = 0.92;
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertTrue(out.none());
        in.hiveMidTip = true;
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertOnly(out, FireReason.HIVE_TIPPING, FireReasons.SUB_TAG_ON_MOVING_CELL);
    }

    @Test
    public void onlyAStillVolleyAtTheSameCellKeepsItsAim() {
        ShotInputs in = healthy();
        FireGate g = new FireGate(params());
        assertFalse("nothing fired yet", g.stillVolley(in));
        g.noteFired(in.tNowS, in.target, in.piece);
        in.tNowS += 0.3;
        assertTrue(g.stillVolley(in));
        in.piece = BallType.OWN_NECTAR;
        assertTrue("the next ball's type does not matter", g.stillVolley(in));
        in.vxMps = 0.3;
        assertFalse("moving: the aim is corrected every loop", g.stillVolley(in));
        in.vxMps = 0.0;
        in.target.id++;
        assertFalse("the CELL changed", g.stillVolley(in));
    }
}
