package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

public class InterlocksTest {
    private Interlocks il;
    private Interlocks.Facts f;

    @Before
    public void setUp() {
        il = new Interlocks();
        f = new Interlocks.Facts();
        f.zeroValid = true;
    }

    @Test
    public void aGoodRobotPassesEveryRow() {
        assertEquals(Refusal.NONE, il.turretAim(f));
        assertEquals(Refusal.NONE, il.feed(f));
        assertEquals(Refusal.NONE, il.collect(f, 4));
        assertEquals(Refusal.NONE, il.liftMove(f));
    }

    @Test
    public void turretAimNeedsAZeroAndNoLatchAndNoPitSwitch() {
        f.zeroValid = false;
        assertEquals(Refusal.ZERO_INVALID, il.turretAim(f));
        f.turretRangeLatched = true;
        assertEquals(Refusal.RANGE_LATCH, il.turretAim(f));
        f.disableTurret = true;
        assertEquals(Refusal.PIT_DISABLED, il.turretAim(f));
    }

    @Test
    public void feedRowsInOrder() {
        f.ehLost = true;
        assertEquals(Refusal.EH_LOST, il.feed(f));
        f.gateFault = true;
        assertEquals(Refusal.GATE_FAULT, il.feed(f));
        f.liftMoving = true;
        assertEquals(Refusal.LIFT_MOVING, il.feed(f));
        f.shovelPose = ShovelPose.SWEEP;
        assertEquals(Refusal.SHOT_SHOVEL_OUT, il.feed(f));
        f.disableShooter = true;
        assertEquals(Refusal.PIT_DISABLED, il.feed(f));
        f.disableShooter = false;
        f.zeroValid = false;
        assertEquals(Refusal.ZERO_INVALID, il.feed(f));
    }

    @Test
    public void noShotWhileTheShovelIsOutOrDocked() {
        for (ShovelPose p : ShovelPose.values()) {
            f.shovelPose = p;
            assertEquals(p.name(), p.isOut() ? Refusal.SHOT_SHOVEL_OUT : Refusal.NONE, il.feed(f));
        }
        f.shovelPose = ShovelPose.GATE;
        f.docked = true;
        assertEquals(Refusal.SHOT_SHOVEL_OUT, il.feed(f));
    }

    @Test
    public void collectNeedsRoomAndAnOpenMouth() {
        f.limitCount = 4;
        assertEquals(Refusal.COUNT_FULL, il.collect(f, 4));
        f.limitCount = 3;
        assertEquals("the S2 fault cap", Refusal.COUNT_FULL, il.collect(f, 3));
        assertEquals(Refusal.NONE, il.collect(f, 4));
        f.shovelPose = ShovelPose.GATE;
        assertEquals("GATE closes the mouth", Refusal.SHOVEL_MOUTH_CLOSED, il.collect(f, 4));
        f.shovelPose = ShovelPose.STOW;
        f.docked = true;
        assertEquals(Refusal.SHOVEL_MOUTH_CLOSED, il.collect(f, 4));
    }

    @Test
    public void theLiftMovesOnlyWithTheShovelStowOrGate() {
        for (ShovelPose p : ShovelPose.values()) {
            f.shovelPose = p;
            boolean ok = p == ShovelPose.STOW || p == ShovelPose.GATE;
            assertEquals(p.name(), ok ? Refusal.NONE : Refusal.LIFT_SHOVEL_OUT, il.liftMove(f));
        }
        f.shovelPose = ShovelPose.STOW;
        f.liftRangeLatched = true;
        assertEquals(Refusal.RANGE_LATCH, il.liftMove(f));
        f.disableLift = true;
        assertEquals(Refusal.PIT_DISABLED, il.liftMove(f));
    }

    @Test
    public void aRefusalRumblesOncePerEpisode() {
        assertTrue(il.episode(Refusal.ZERO_INVALID));
        assertFalse(il.episode(Refusal.ZERO_INVALID));
        assertFalse(il.episode(Refusal.NONE));
        assertTrue(il.episode(Refusal.ZERO_INVALID));
        assertTrue(il.episode(Refusal.GATE_FAULT));
        assertFalse(il.episode(null));
    }
}
