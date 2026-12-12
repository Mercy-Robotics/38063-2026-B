package org.firstinspires.ftc.teamcode.queenbee.logic.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Shooter;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.junit.Test;

/** One-button fire: each ball fires only when every check passes. */
public class FireControlTest {
    private static FireControl.Inputs ready() {
        FireControl.Inputs in = new FireControl.Inputs();
        in.fireHeld = true;
        in.s2Staged = true;
        in.head = BallType.POLLEN;
        in.targetRpm = 2000;
        in.flywheelRpm = 2000;
        in.inBandSec = 1.0;
        return in;
    }

    @Test
    public void aStalledTurretOrASuspectZeroBlocksAimedShotsOnly() {
        FireControl.Inputs in = ready();
        in.turretStalled = true;
        assertEquals(FireControl.Block.TURRET_STALLED, FireControl.check(in));
        in = ready();
        in.zeroSuspect = true;
        assertEquals(FireControl.Block.ZERO_SUSPECT, FireControl.check(in));
        in = ready();
        in.zeroUnverified = true;
        assertEquals(FireControl.Block.ZERO_UNVERIFIED, FireControl.check(in));
        // MANUAL and hand shots (turret locked forward, chassis aim) skip them.
        in.turretStalled = true;
        in.zeroSuspect = true;
        in.manualAim = true;
        assertEquals(FireControl.Block.NONE, FireControl.check(in));
    }

    @Test
    public void allChecksPassFires() {
        assertEquals(FireControl.Block.NONE, FireControl.check(ready()));
    }

    @Test
    public void eachCheckBlocks() {
        FireControl.Inputs in = ready();
        in.fireHeld = false;
        assertEquals(FireControl.Block.NOT_REQUESTED, FireControl.check(in));
        in = ready();
        in.s2Staged = false;
        assertEquals(FireControl.Block.NO_BALL, FireControl.check(in));
        in = ready();
        in.unconfirmed = 2;
        assertEquals(FireControl.Block.UNCONFIRMED, FireControl.check(in));
        in = ready();
        in.flywheelRpm = 1900;
        assertEquals(FireControl.Block.FLYWHEEL, FireControl.check(in));
        in = ready();
        in.turretErrorDeg = 5;
        assertEquals(FireControl.Block.TURRET, FireControl.check(in));
        in = ready();
        in.turretFlipping = true;
        assertEquals(FireControl.Block.TURRET_FLIPPING, FireControl.check(in));
        in = ready();
        in.robotSpeedMps = 1.0;
        assertEquals(FireControl.Block.MOVING, FireControl.check(in));
        in = ready();
        in.liftAtTarget = false;
        assertEquals(FireControl.Block.LIFT, FireControl.check(in));
        in = ready();
        in.inRange = false;
        assertEquals(FireControl.Block.OUT_OF_RANGE, FireControl.check(in));
    }

    @Test
    public void nectarWaitsLongerToRecover() {
        FireControl.Inputs in = ready();
        in.sinceLastShotSec = (Shooter.POLLEN_RECOVERY_SEC + Shooter.NECTAR_RECOVERY_SEC) / 2;
        in.inBandSec = in.sinceLastShotSec;
        in.lastShotNectar = false;
        assertEquals(FireControl.Block.NONE, FireControl.check(in));
        in.lastShotNectar = true;
        assertEquals(FireControl.Block.RECOVERY, FireControl.check(in));
    }

    @Test
    public void manualAimSkipsTheTurretAndRangeChecks() {
        FireControl.Inputs in = ready();
        in.manualAim = true;
        in.turretHomed = false;
        in.inRange = false;
        assertEquals(FireControl.Block.NONE, FireControl.check(in));
    }

    @Test
    public void fireNeedsARecentLimelightFix() {
        // Decision 13: fire only with a Limelight fix captured within the window (tunable), unless the rule is off.
        assertTrue(FireControl.visionFix(true, 0.5, 3.0));
        assertTrue(FireControl.visionFix(true, 3.0, 3.0));
        assertFalse(FireControl.visionFix(true, 3.2, 3.0));
        assertFalse(FireControl.visionFix(true, Double.POSITIVE_INFINITY, 3.0));
        assertTrue(FireControl.visionFix(false, Double.POSITIVE_INFINITY, 3.0));
        assertEquals("no recent Limelight fix", FireControl.Block.VISION.text);
    }
}
