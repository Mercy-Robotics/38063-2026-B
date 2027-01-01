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

public class ShotSolutionLogTest {
    @Test
    public void solutionRecordSizeIsFixed() {
        LogRecord r = new LogRecord();
        r.clear();
        new ShotSolution().write(r);
        assertEquals(3 * 4 + 36 * 4, r.position());
    }

    @Test
    public void fireReasonsKeepTheFirstReasonAndItsSub() {
        FireReasons f = new FireReasons();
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
        f.clearReason(FireReason.NO_SOLUTION);
        assertSame(FireReason.WHEEL_NOT_AT_SPEED, f.first());
        assertEquals(0, f.subOf(FireReason.NO_SOLUTION));
        assertEquals(2, f.count());
    }

    /** Logs hold these codes, so their order is fixed. */
    @Test
    public void reasonCodesAreFixed() {
        String[] names = {"NO_SOLUTION", "MISS_TOO_BIG", "WHEEL_NOT_AT_SPEED", "TURRET_OFF_TARGET", "TILTED", "ROCKING",
                "TURRET_CLAMPED", "HOOD_OFF_TARGET", "ZERO_INVALID", "NO_RECENT_FIX", "TOO_FAST", "TURNING_TOO_FAST",
                "ACCEL_TOO_HIGH", "LIFT_MOVING", "NO_BALL_STAGED", "HIVE_TIPPING", "OUTSIDE_ENVELOPE", "LOOP_OVERRUN",
                "SURFACE_REBUILDING", "EH_LOST", "GATE_FAULT", "LOW_BATTERY", "HOLD_FIRE", "RULE_LOCK", "VERIFY_STALE",
                "UNCALIBRATED", "FEED_SHORT"};
        assertEquals(names.length, FireReason.values().length);
        for (int i = 0; i < names.length; i++) {
            FireReason r = FireReason.of(i);
            assertEquals(names[i], r.name());
            assertEquals(i, r.code);
            assertEquals(1L << i, r.bit());
        }
        assertNull(FireReason.of(names.length));
        assertNull(FireReason.of(-1));
        for (int i = 0; i < 14; i++) {
            assertFalse("bit " + i, "?".equals(NoShotReason.name(1 << i)));
        }
        assertEquals(NoShotReason.NO_TARGET, 1 << 13);
        assertEquals(NoShotReason.OUT_OF_SURFACE,
                NoShotReason.first(NoShotReason.OUT_OF_SURFACE | NoShotReason.BLOCKED));
        assertEquals(0, NoShotReason.first(0));
    }

    @Test
    public void validateTurnsNonFiniteIntoMissing() {
        ShotInputs in = new ShotInputs();
        in.reset();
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
    public void resetLeavesTheMechanismsUnknown() {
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
