package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * FAULT_RANGE (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.3): a measured position past its range latches once, stays
 * latched when the reading comes back, ignores NaN and unevaluated loops, and clears only by a re-home (turret) or the
 * next INIT confirm. On the whole superstructure a latched lift gets no power, and the fault shows on the LED and the
 * rumble once.
 */
public class FaultRangeTest {
    @Test
    public void theLatchHoldsUntilClearedByItsOwner() {
        RangeLatch r = new RangeLatch("Lift");
        assertFalse(r.update(0.05, 0.0, 0.1, true));
        assertFalse(r.update(Double.NaN, 0.0, 0.1, true));
        assertFalse("not evaluated", r.update(0.5, 0.0, 0.1, false));
        assertTrue(r.update(0.12, 0.0, 0.1, true));
        assertTrue(r.raisedThisLoop());
        assertEquals(0.12, r.latchedAt(), 0.0);
        assertTrue(r.update(0.05, 0.0, 0.1, true));
        assertFalse("raised once", r.raisedThisLoop());
        r.clearByRehome();
        assertFalse(r.latched());
        assertTrue(r.update(-0.01, 0.0, 0.1, true));
        r.clearByInitConfirm();
        assertFalse(r.latched());
        assertTrue(Double.isNaN(r.latchedAt()));
        assertEquals("Lift", r.name());
    }

    @Test
    public void aLatchedLiftGetsNoPowerAndShowsTheFault() {
        SuperRig rig = new SuperRig();
        rig.startTeleOp();
        for (int k = 0; k < 5; k++) {
            rig.loop();
        }
        assertFalse(rig.s().rangeLatched(SuperState.Mech.LIFT));
        rig.in.lift.rawCounts = Math.round(0.2 * QbConfig.Lift.COUNTS_PER_M);
        rig.loop(); // the height is read in step 11; step 9 judges it the next loop
        rig.loop();
        assertTrue(rig.s().rangeLatched(SuperState.Mech.LIFT));
        assertTrue((rig.s().rumbleFlags & SuperState.RUMBLE_FAULT) != 0);
        assertTrue((rig.s().ledFlags & SuperState.LED_FAULT) != 0);
        rig.in.lift.rawCounts = 0;
        rig.req.liftUpHold = true;
        for (int k = 0; k < 50; k++) {
            rig.loop();
            assertTrue(rig.s().rangeLatched(SuperState.Mech.LIFT));
            assertEquals(0.0, rig.out.lift.power, 0.0);
        }
        assertEquals("the rumble fires on the raising loop only", 0, rig.s().rumbleFlags & SuperState.RUMBLE_FAULT);
    }

    @Test
    public void aTurretPastItsRangeLatches() {
        SuperRig rig = new SuperRig();
        rig.startTeleOp();
        for (int k = 0; k < 5; k++) {
            rig.loop();
        }
        assertFalse(rig.s().rangeLatched(SuperState.Mech.TURRET));
        // a few degrees past the -200 deg stop it was zeroed on: the encoder slipped
        rig.in.turret.rawCounts = -Math.round(8.0 * QbConfig.Turret.COUNTS_PER_DEG);
        rig.loop();
        rig.loop();
        assertTrue(rig.s().rangeLatched(SuperState.Mech.TURRET));
        assertTrue((rig.s().ledFlags & SuperState.LED_FAULT) != 0);
    }
}
