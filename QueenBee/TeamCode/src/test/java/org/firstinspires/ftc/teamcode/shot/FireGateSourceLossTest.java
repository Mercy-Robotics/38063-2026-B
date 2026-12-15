package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.function.Consumer;

import org.junit.Test;

/**
 * FireGate source loss (SHOT-PHYSICS.md 12.4, S6; M4-PLAN.md 1.1, G23): each sensor-fed term (fix age, pose trust, wheel
 * observer, turret, hood feedback, lift, IMU tilt and rate, S2, gate, battery, velocity) refuses when its source is
 * stale, missing, faulted, or non-finite (NaN and infinity, cleared by {@link ShotInputs#validate}); TILTED and ROCKING
 * fail closed.
 */
public class FireGateSourceLossTest {
    private static final double NAN = Double.NaN;
    private static final double INF = Double.POSITIVE_INFINITY;

    private static FireReasons run(Consumer<ShotInputs> spoil) {
        ShotParams p = FireGateTest.params();
        ShotInputs in = FireGateTest.healthy();
        ShotSolution s = FireGateTest.solution(in);
        spoil.accept(in);
        in.validate();
        FireReasons out = new FireReasons();
        new FireGate(p).evaluate(in, s, FireMode.AIM_ASSIST, NAN, out);
        assertFalse(out.permit);
        return out;
    }

    private static void blocks(FireReason r, int sub, Consumer<ShotInputs> spoil) {
        FireReasons out = run(spoil);
        assertTrue(r + " should block (first " + out.first() + ")", out.isBlocked(r));
        assertEquals(r + " sub", sub, out.subOf(r));
    }

    @Test
    public void healthyBaselinePermits() {
        ShotInputs in = FireGateTest.healthy();
        assertEquals(0, in.validate());
        FireReasons out = new FireReasons();
        new FireGate(FireGateTest.params()).evaluate(in, FireGateTest.solution(in), FireMode.AIM_ASSIST, NAN, out);
        assertTrue(out.permit);
    }

    @Test
    public void fixAge() {
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_STALE, in -> in.fixAgeS = 3.0);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_MISSING, in -> in.fixAgeS = ShotInputs.MISSING_AGE_S);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_MISSING, in -> in.fixAgeS = NAN);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_MISSING, in -> in.fixAgeS = INF);
    }

    @Test
    public void poseTrust() {
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, in -> in.poseTrusted = false);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, in -> in.headingSuspect = true);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, in -> in.xM = NAN);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, in -> in.thetaRad = INF);
        blocks(FireReason.NO_RECENT_FIX, FireReasons.SUB_POSE_UNTRUSTED, in -> in.covXX = NAN);
    }

    @Test
    public void wheelObserver() {
        blocks(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_MISSING, in -> in.wheelValid = false);
        blocks(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_STALE, in -> in.wheelAgeS = 0.2);
        blocks(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_MISSING, in -> in.wheelRadPerS = NAN);
        blocks(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_MISSING, in -> in.wheelVarRel = INF);
    }

    @Test
    public void turret() {
        blocks(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_MISSING, in -> in.turretValid = false);
        blocks(FireReason.ZERO_INVALID, FireReasons.SUB_MISSING, in -> in.turretValid = false);
        blocks(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_STALE, in -> in.turretAgeS = 0.2);
        blocks(FireReason.TURRET_OFF_TARGET, FireReasons.SUB_MISSING, in -> in.turretRad = NAN);
        blocks(FireReason.ZERO_INVALID, FireReasons.SUB_MISSING, in -> in.turretRateRadPerS = INF);
    }

    @Test
    public void hoodFeedback() {
        blocks(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_MISSING, in -> in.hoodFeedbackValid = false);
        blocks(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_STALE, in -> in.hoodAgeS = 0.2);
        blocks(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_MISSING, in -> in.hoodRad = NAN);
        blocks(FireReason.HOOD_OFF_TARGET, FireReasons.SUB_MISSING, in -> in.hoodRateRadPerS = -INF);
    }

    @Test
    public void lift() {
        blocks(FireReason.LIFT_MOVING, FireReasons.SUB_UNKNOWN_STATE, in -> in.liftKnown = false);
        blocks(FireReason.LIFT_MOVING, FireReasons.SUB_UNKNOWN_STATE, in -> in.liftM = NAN);
        blocks(FireReason.LIFT_MOVING, FireReasons.SUB_UNKNOWN_STATE, in -> in.liftSpeedMps = INF);
        blocks(FireReason.LIFT_MOVING, FireReasons.SUB_NONE, in -> in.liftSpeedMps = 0.05);
    }

    @Test
    public void imuTiltFailsClosed() {
        blocks(FireReason.TILTED, FireReasons.SUB_MISSING, in -> in.imuValid = false);
        blocks(FireReason.TILTED, FireReasons.SUB_TILT_UNKNOWN, in -> in.tiltUnknown = true);
        blocks(FireReason.TILTED, FireReasons.SUB_STALE, in -> in.imuAgeS = 0.2);
        blocks(FireReason.TILTED, FireReasons.SUB_STALE, in -> in.imuReadPeriodS = 0.0);
        blocks(FireReason.TILTED, FireReasons.SUB_MISSING, in -> in.pitchRad = NAN);
        blocks(FireReason.TILTED, FireReasons.SUB_MISSING, in -> in.rollRad = INF);
    }

    @Test
    public void imuRateFailsClosed() {
        blocks(FireReason.ROCKING, FireReasons.SUB_SHORT_HISTORY, in -> {
            in.imuFast = true;
            in.tiltRateWindowFull = false;
        });
        blocks(FireReason.ROCKING, FireReasons.SUB_NONE, in -> {
            in.imuFast = true;
            in.tiltRateRadPerS = 0.5;
        });
        // a non-finite rate clears the IMU: TILTED refuses
        blocks(FireReason.TILTED, FireReasons.SUB_MISSING, in -> {
            in.imuFast = true;
            in.tiltRateRadPerS = NAN;
        });
    }

    @Test
    public void ballSensorGateBatteryVelocity() {
        blocks(FireReason.NO_BALL_STAGED, FireReasons.SUB_NONE, in -> in.ballStaged = false);
        blocks(FireReason.GATE_FAULT, FireReasons.SUB_FAULT, in -> in.gateFault = true);
        blocks(FireReason.GATE_FAULT, FireReasons.SUB_UNKNOWN_STATE, in -> in.gatePhaseRad = NAN);
        blocks(FireReason.LOW_BATTERY, FireReasons.SUB_MISSING, in -> in.batteryV = NAN);
        blocks(FireReason.TOO_FAST, FireReasons.SUB_MISSING, in -> in.vxMps = NAN);
        blocks(FireReason.TOO_FAST, FireReasons.SUB_MISSING, in -> in.axMps2 = INF);
    }

    @Test
    public void nonFiniteSolutionValuesRefuse() {
        ShotParams p = FireGateTest.params();
        ShotInputs in = FireGateTest.healthy();
        ShotSolution s = FireGateTest.solution(in);
        s.pMake = NAN;
        FireReasons out = new FireReasons();
        new FireGate(p).evaluate(in, s, FireMode.AIM_ASSIST, NAN, out);
        assertTrue(out.isBlocked(FireReason.MISS_TOO_BIG));
        s = FireGateTest.solution(in);
        s.wheelRadPerS = NAN;
        new FireGate(p).evaluate(in, s, FireMode.AIM_ASSIST, NAN, out);
        assertTrue(out.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        s = FireGateTest.solution(in);
        s.turretRad = NAN;
        new FireGate(p).evaluate(in, s, FireMode.AIM_ASSIST, NAN, out);
        assertTrue(out.isBlocked(FireReason.TURRET_OFF_TARGET));
        s = FireGateTest.solution(in);
        s.hoodRad = INF;
        new FireGate(p).evaluate(in, s, FireMode.AIM_ASSIST, NAN, out);
        assertTrue(out.isBlocked(FireReason.HOOD_OFF_TARGET));
    }
}
