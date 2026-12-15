package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * Interlocks (M5-PLAN.md 1.1 SUPER row): the ARCHITECTURE.md 10.4 rows plus the M5-PLAN.md 5.3 shovel rows
 * [VERIFY SHOVEL-v2], each refusal named, the first blocker in the table's order wins, and the refusal rumbles once
 * per episode.
 */
public class InterlocksTest {
    private Interlocks il;
    private Interlocks.Facts f;

    @Before
    public void setUp() {
        il = new Interlocks();
        f = new Interlocks.Facts();
        f.zeroValid = true;
        f.liftDown = true;
        f.deployStandoff = true;
        f.sweepClear = true;
        f.dockAligned = true;
        f.pocketsEmpty = true;
        f.intakeForward = true;
    }

    @Test
    public void aGoodRobotPassesEveryRow() {
        assertEquals(Refusal.NONE, il.turretAim(f));
        assertEquals(Refusal.NONE, il.feed(f));
        assertEquals(Refusal.NONE, il.collect(f, 4));
        assertEquals(Refusal.NONE, il.liftMove(f));
        assertEquals(Refusal.NONE, il.rehome(f));
        assertEquals(Refusal.NONE, il.sweepOut(f));
        assertEquals(Refusal.NONE, il.sweepReturn(f));
        assertEquals(Refusal.NONE, il.seat(f));
        assertEquals(Refusal.NONE, il.drain(f));
        assertEquals(Refusal.NONE, il.lob(f));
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
    public void theRehomeNeedsTheShovelIn() {
        f.shovelPose = ShovelPose.DRAIN;
        assertEquals(Refusal.REHOME_SHOVEL_OUT, il.rehome(f));
        f.shovelPose = ShovelPose.GATE;
        assertEquals(Refusal.NONE, il.rehome(f));
        f.disableTurret = true;
        assertEquals(Refusal.PIT_DISABLED, il.rehome(f));
    }

    @Test
    public void sweepOutRowsInOrder() {
        f.deployStandoff = false;
        assertEquals(Refusal.SHOVEL_DEPLOY_STANDOFF, il.sweepOut(f));
        f.deployStandoff = true;
        f.sweepClear = false;
        assertEquals(Refusal.SHOVEL_DEPLOY_STANDOFF, il.sweepOut(f));
        f.liftDown = false;
        assertEquals(Refusal.LIFT_NOT_DOWN, il.sweepOut(f));
        f.limitCount = 1;
        assertEquals(Refusal.FLOWER_NOT_EMPTY, il.sweepOut(f));
        f.s2Fault = true;
        assertEquals(Refusal.S2_FAULT, il.sweepOut(f));
        f.forcedPark = true;
        assertEquals(Refusal.SHOVEL_FORCED_PARK, il.sweepOut(f));
        f.shovelRangeLatched = true;
        assertEquals(Refusal.SHOVEL_FAULT, il.sweepOut(f));
        f.disableShovel = true;
        assertEquals(Refusal.PIT_DISABLED, il.sweepOut(f));
    }

    @Test
    public void sweepReturnNeedsTheStandoff() {
        f.deployStandoff = false;
        assertEquals(Refusal.SHOVEL_DEPLOY_STANDOFF, il.sweepReturn(f));
    }

    @Test
    public void thePocketInterlockGuardsSeatAndDrain() {
        f.pocketsEmpty = false;
        assertEquals(Refusal.SHOVEL_POCKET, il.seat(f));
        assertEquals(Refusal.SHOVEL_POCKET, il.drain(f));
        f.pocketsEmpty = true;
        f.intakeForward = false;
        assertEquals(Refusal.SHOVEL_ROLLER_OFF, il.drain(f));
        f.dockAligned = false;
        assertEquals(Refusal.SHOVEL_DOCK_GATE, il.seat(f));
    }

    @Test
    public void dockedMovesAreOnlyInsertAndDrain() {
        f.docked = false;
        for (ShovelPose p : ShovelPose.values()) {
            assertEquals(Refusal.NONE, il.dockedMove(f, p));
        }
        f.docked = true;
        assertEquals("GATE never while docked", Refusal.SHOVEL_DOCK_GATE, il.dockedMove(f, ShovelPose.GATE));
        assertEquals(Refusal.NONE, il.dockedMove(f, ShovelPose.INSERT));
        assertEquals(Refusal.NONE, il.dockedMove(f, ShovelPose.DRAIN));
        assertEquals(Refusal.SHOVEL_DOCKED_MOVE, il.dockedMove(f, ShovelPose.SWEEP));
        assertEquals(Refusal.SHOVEL_DOCKED_MOVE, il.dockedMove(f, ShovelPose.STOW));
    }

    @Test
    public void theLobNeedsTheShovelStowed() {
        f.shovelPose = ShovelPose.GATE;
        assertEquals(Refusal.LOB_SHOVEL_NOT_STOWED, il.lob(f));
    }

    @Test
    public void everyRefusalHasAName() {
        for (Refusal r : Refusal.values()) {
            assertFalse(r.name(), r.toString().isEmpty());
        }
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
