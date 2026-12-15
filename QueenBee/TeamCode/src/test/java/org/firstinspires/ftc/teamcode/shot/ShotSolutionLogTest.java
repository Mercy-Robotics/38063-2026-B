package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1 and 3.1: the shot solution and the fire-gate record round-trip through {@link LogRecord} (the solution
 * in about 150 bytes, float32 values); the shot inputs round-trip exactly and {@code validate()} turns every non-finite
 * sensor value into "missing"; the reason codes are fixed and complete.
 */
public class ShotSolutionLogTest {
    /** Sets every non-final primitive field of {@code o} to a value unlike its default, distinct per field. */
    private static int fillDistinct(Object o, double scale) throws IllegalAccessException {
        int i = 0;
        for (Field f : o.getClass().getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isStatic(m) || Modifier.isFinal(m)) {
                continue;
            }
            f.setAccessible(true);
            Class<?> t = f.getType();
            i++;
            if (t == double.class) {
                f.setDouble(o, scale * (i + 0.123456789));
            } else if (t == int.class) {
                f.setInt(o, 3 + i);
            } else if (t == long.class) {
                f.setLong(o, 1000L + i);
            } else if (t == boolean.class) {
                f.setBoolean(o, true);
            }
        }
        return i;
    }

    @Test
    public void solutionRoundTripsInAbout150Bytes() throws Exception {
        ShotSolution s = new ShotSolution();
        fillDistinct(s, 0.37);
        s.piece = BallType.OWN_NECTAR;
        s.lookups = 63;
        s.rk4Steps = 500;
        s.passes = 3;
        LogRecord r = new LogRecord();
        r.clear();
        s.write(r);
        int bytes = r.position();
        assertTrue("bytes " + bytes, bytes >= 140 && bytes <= 160);
        r.flip();
        ShotSolution back = new ShotSolution();
        back.read(r);
        assertFalse(r.underflowed());
        for (Field f : ShotSolution.class.getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isStatic(m)) {
                continue;
            }
            f.setAccessible(true);
            if (f.getName().equals("solveS")) {
                assertEquals(0.0, back.solveS, 0.0); // diagnostics, not logged
                continue;
            }
            if (f.getType() == double.class) {
                assertEquals(f.getName(), (float) f.getDouble(s), f.getDouble(back), 0.0);
            } else {
                assertEquals(f.getName(), f.get(s), f.get(back));
            }
        }
        ShotSolution c = new ShotSolution();
        c.copyFrom(s);
        assertEquals(s.releaseZ, c.releaseZ, 0.0);
        c.clear();
        assertFalse(c.feasible);
        assertSame(BallType.UNKNOWN, c.piece);
    }

    @Test
    public void fireRecordRoundTripsAndKeepsTheFirstReason() {
        FireReasons f = new FireReasons();
        f.clear();
        assertTrue(f.none());
        assertNull(f.first());
        f.block(FireReason.WHEEL_NOT_AT_SPEED, FireReasons.SUB_STALE);
        f.block(FireReason.NO_SOLUTION, NoShotReason.OUT_OF_RANGE_FAR);
        f.block(FireReason.UNCALIBRATED, FireReasons.SUB_STAGE);
        f.block(FireReason.UNCALIBRATED, FireReasons.SUB_LOB_BENCH); // the first sub-reason stays
        assertEquals(3, f.count());
        assertSame(FireReason.NO_SOLUTION, f.first());
        assertEquals(NoShotReason.OUT_OF_RANGE_FAR, f.subOf(FireReason.NO_SOLUTION));
        assertEquals(FireReasons.SUB_STAGE, f.subOf(FireReason.UNCALIBRATED));
        f.modeCode = FireMode.AUTO_SCORE.code;
        f.pMake = 0.8123;
        f.qFix = 0.9;
        f.qPose = 0.7;
        f.confidence = 83.2;
        f.minP = 0.8;
        f.loopsOk = 1;
        f.inVolley = true;
        LogRecord r = new LogRecord();
        r.clear();
        f.write(r);
        r.flip();
        FireReasons back = new FireReasons();
        back.read(r);
        assertFalse(r.underflowed());
        assertEquals(f.blocking, back.blocking);
        assertEquals(f.firstCode, back.firstCode);
        for (int i = 0; i < FireReason.COUNT; i++) {
            assertEquals(f.sub[i], back.sub[i]);
        }
        assertEquals((float) f.pMake, back.pMake, 0.0);
        assertEquals((float) f.confidence, back.confidence, 0.0);
        assertEquals(f.modeCode, back.modeCode);
        assertTrue(back.inVolley);
        // clearing exactly one reason moves the first reason on
        back.clearReason(FireReason.NO_SOLUTION);
        assertSame(FireReason.WHEEL_NOT_AT_SPEED, back.first());
        assertEquals(0, back.subOf(FireReason.NO_SOLUTION));
        assertEquals(2, back.count());
        FireReasons copy = new FireReasons();
        copy.copyFrom(back);
        assertEquals(back.blocking, copy.blocking);
    }

    @Test
    public void reasonCodesAreFixedAndComplete() {
        String[] names = {"NO_SOLUTION", "MISS_TOO_BIG", "WHEEL_NOT_AT_SPEED", "TURRET_OFF_TARGET", "TILTED", "ROCKING",
                "TURRET_CLAMPED", "HOOD_OFF_TARGET", "ZERO_INVALID", "NO_RECENT_FIX", "TOO_FAST", "TURNING_TOO_FAST",
                "ACCEL_TOO_HIGH", "LIFT_MOVING", "NO_BALL_STAGED", "HIVE_TIPPING", "OUTSIDE_ENVELOPE", "LOOP_OVERRUN",
                "SURFACE_REBUILDING", "EH_LOST", "GATE_FAULT", "LOW_BATTERY", "HOLD_FIRE", "RULE_LOCK", "VERIFY_STALE",
                "UNCALIBRATED"};
        assertEquals(26, FireReason.COUNT);
        assertEquals(26, FireReason.values().length);
        for (int i = 0; i < names.length; i++) {
            FireReason r = FireReason.of(i);
            assertEquals(names[i], r.name());
            assertEquals(i, r.code);
            assertEquals(1L << i, r.bit());
        }
        assertNull(FireReason.of(26));
        assertNull(FireReason.of(-1));
        // the 14 no-shot bits, distinct, in order
        int seen = 0;
        for (int i = 0; i < NoShotReason.COUNT; i++) {
            int b = NoShotReason.bit(i);
            assertEquals(0, seen & b);
            seen |= b;
            assertFalse("?".equals(NoShotReason.name(b)));
        }
        assertEquals(NoShotReason.NO_TARGET, 1 << 13);
        assertEquals(NoShotReason.ALL, (1 << 14) - 1);
        assertEquals(NoShotReason.OUT_OF_SURFACE,
                NoShotReason.first(NoShotReason.OUT_OF_SURFACE | NoShotReason.BLOCKED));
        assertEquals(0, NoShotReason.first(0));
        // the modes
        assertEquals(5, FireMode.values().length);
        for (FireMode m : FireMode.values()) {
            assertSame(m, FireMode.of(m.code));
        }
        assertNull(FireMode.of(9));
        assertTrue(FireMode.MANUAL.isPreset());
        assertTrue(FireMode.HAND_SHOT.isPreset());
        assertFalse(FireMode.AUTO.isPreset());
    }

    @Test
    public void inputsRoundTripExactly() throws Exception {
        ShotInputs in = new ShotInputs();
        fillDistinct(in, 0.01);
        in.piece = BallType.POLLEN;
        LogRecord r = new LogRecord();
        r.clear();
        in.write(r);
        r.flip();
        ShotInputs back = new ShotInputs();
        back.read(r);
        assertFalse(r.underflowed());
        for (Field f : ShotInputs.class.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers()) || f.getType() == ShotTarget.class) {
                continue;
            }
            f.setAccessible(true);
            assertEquals(f.getName(), f.get(in), f.get(back));
        }
        ShotInputs copy = new ShotInputs();
        copy.copyFrom(in);
        assertEquals(in.camAgeS, copy.camAgeS, 0.0);
    }

    @Test
    public void validateTurnsNonFiniteIntoMissing() {
        ShotInputs in = new ShotInputs();
        in.reset();
        // a clean, fully known loop
        in.poseValid = true;
        in.poseTrusted = true;
        in.xM = 1;
        in.velocityValid = true;
        in.turretValid = true;
        in.turretAgeS = 0.01;
        in.hoodFeedbackValid = true;
        in.hoodAgeS = 0.01;
        in.wheelValid = true;
        in.wheelRadPerS = 250;
        in.wheelAgeS = 0.01;
        in.liftKnown = true;
        in.gateKnown = true;
        in.imuValid = true;
        in.imuAgeS = 0.01;
        in.batteryValid = true;
        in.batteryV = 12.5;
        in.fixAgeS = 0.2;
        in.camAgeS = 0.05;
        assertEquals(0, in.validate());
        assertTrue(in.poseValid && in.wheelValid && in.imuValid);
        // one bad value per group
        in.thetaRad = Double.NaN;
        in.vyMps = Double.POSITIVE_INFINITY;
        in.covTT = Double.NaN;
        in.fixAgeS = -1;
        in.turretRad = Double.NaN;
        in.hoodRad = Double.NEGATIVE_INFINITY;
        in.wheelAgeS = Double.NaN;
        in.liftM = Double.NaN;
        in.gatePhaseRad = Double.NaN;
        in.pitchRad = Double.NaN;
        in.readToWriteS = Double.NaN;
        in.batteryV = Double.NaN;
        in.camAimX = Double.NaN;
        in.timeLeftS = Double.POSITIVE_INFINITY;
        int bits = in.validate();
        assertEquals((1 << 14) - 1, bits);
        assertEquals(bits, in.missingBits);
        assertFalse(in.poseValid);
        assertFalse(in.poseTrusted);
        assertFalse(in.velocityValid);
        assertFalse(in.turretValid);
        assertFalse(in.hoodFeedbackValid);
        assertFalse(in.wheelValid);
        assertFalse(in.liftKnown);
        assertFalse(in.gateKnown);
        assertFalse(in.imuValid);
        assertFalse(in.batteryValid);
        assertFalse(in.cellTagsVisible);
        assertEquals(ShotInputs.MISSING_AGE_S, in.fixAgeS, 0.0);
        assertEquals(ShotInputs.MISSING_AGE_S, in.wheelAgeS, 0.0);
        assertEquals(ShotInputs.MISSING_AGE_S, in.imuAgeS, 0.0);
        assertEquals(0.0, in.thetaRad, 0.0);
        assertEquals(0.0, in.readToWriteS, 0.0);
        // nothing non-finite is left anywhere
        for (Field f : ShotInputs.class.getDeclaredFields()) {
            if (f.getType() == double.class && !Modifier.isStatic(f.getModifiers())) {
                try {
                    assertTrue(f.getName(), Double.isFinite(f.getDouble(in)));
                } catch (IllegalAccessException e) {
                    throw new AssertionError(e);
                }
            }
        }
    }

    @Test
    public void resetLeavesTheM5SourcesUnknown() {
        ShotInputs in = new ShotInputs();
        in.ballStaged = true;
        in.gateKnown = true;
        in.liftKnown = true;
        in.reset();
        assertFalse(in.ballStaged);
        assertFalse(in.gateKnown);
        assertFalse(in.liftKnown);
        assertSame(BallType.UNKNOWN, in.piece);
        assertFalse(in.target.valid);
        assertEquals(ShotInputs.MISSING_AGE_S, in.fixAgeS, 0.0);
    }

    @Test
    public void targetHoldsAtMostFivePointsAndEightCapsules() {
        ShotTarget t = new ShotTarget();
        for (int i = 0; i < ShotTarget.MAX_POLY; i++) {
            assertTrue(t.addPolyPoint(i, i));
        }
        assertFalse(t.addPolyPoint(9, 9));
        for (int i = 0; i < ShotTarget.MAX_OBSTACLES; i++) {
            assertTrue(t.addObstacle(0, 0, 0, 1, 1, 1, 0.02));
        }
        assertFalse(t.addObstacle(0, 0, 0, 1, 1, 1, 0.02));
        t.valid = true;
        t.kind = ShotTarget.KIND_HIVE_CELL;
        t.id = 3;
        ShotTarget c = new ShotTarget();
        c.copyFrom(t);
        assertTrue(c.sameTargetAs(t));
        assertEquals(5, c.polyCount);
        assertEquals(8, c.obstacleCount);
        c.clear();
        assertFalse(c.valid);
        assertEquals(0, c.polyCount);
        assertFalse(c.sameTargetAs(t));
    }
}
