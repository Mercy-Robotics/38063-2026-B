package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.junit.Test;

/**
 * EhLossGuard (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.4): an EH loss is stale data, never data: no decision is
 * made on zeroed encoders, the EH outputs are zero while lost and for the settle loop after, and on resume the lift
 * re-zeros (REZERO) because its encoder restarted at 0. The turret (CH servos, a CH encoder) keeps its zero.
 */
public class EhLossGuardTest {
    private static HubInputs hub(HubInputs.Link link, boolean bulk) {
        HubInputs h = new HubInputs();
        h.ehLink = link;
        h.ehBulkOk = bulk;
        return h;
    }

    @Test
    public void lossAndResumeEventsAndTheSettleLoop() {
        EhLossGuard g = new EhLossGuard();
        g.update(hub(HubInputs.Link.LINK_OK, true));
        assertFalse(g.stale());
        assertEquals(EhLossGuard.Event.NONE, g.event());
        g.update(hub(HubInputs.Link.QUARANTINE, false));
        assertTrue(g.lost());
        assertTrue(g.stale());
        assertEquals(EhLossGuard.Event.LOST, g.event());
        assertTrue(g.liftZeroLost());
        g.update(hub(HubInputs.Link.QUARANTINE, false));
        assertEquals(EhLossGuard.Event.NONE, g.event());
        g.update(hub(HubInputs.Link.LINK_OK, true));
        assertEquals(EhLossGuard.Event.RESUMED, g.event());
        assertTrue(g.rezeroLift());
        assertTrue("the first fresh loop is still stale", g.stale());
        g.update(hub(HubInputs.Link.LINK_OK, true));
        assertFalse(g.stale());
    }

    @Test
    public void aFailedBulkReadIsALossAndFinalIsKnown() {
        EhLossGuard g = new EhLossGuard();
        g.update(hub(HubInputs.Link.LINK_OK, false));
        assertTrue(g.lost());
        g.update(hub(HubInputs.Link.LOST_FINAL, false));
        assertTrue(g.finalLoss());
        g.update(null);
        assertTrue(g.lost());
        g.reset();
        assertFalse(g.lost());
        assertFalse(g.stale());
        assertFalse(g.finalLoss());
    }

    @Test
    public void whileLostTheEhOutputsAreZeroAndNothingIsDecided() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        for (int k = 0; k < 5; k++) {
            r.loop();
        }
        assertTrue(r.sup.lift.zeroValid());
        assertTrue(r.sup.zero.valid());
        r.in.hub.ehLink = HubInputs.Link.QUARANTINE;
        r.in.hub.ehBulkOk = false;
        // the EH encoders read zero while lost: nothing may be decided from them
        r.in.lift.rawCounts = 0;
        r.in.lift.rawCountsPerS = 0.0;
        r.in.intake.rollerCountsPerS = 0.0;
        r.in.indexer.rollerCountsPerS = 0.0;
        r.req.clear();
        r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
        for (int k = 0; k < 100; k++) {
            r.loop();
            assertTrue(r.s().ehLost);
            assertEquals(0.0, r.out.intake.rollerPower, 0.0);
            assertEquals(0.0, r.out.indexer.rollerPower, 0.0);
            assertEquals(0.0, r.out.lift.power, 0.0);
            assertEquals(0.0, r.out.shooter.wheelPower, 0.0);
            for (SuperState.Jam j : r.s().jam) {
                assertEquals("no jam decided on stale data", SuperState.JamState.NORMAL, j.state);
            }
        }
        assertFalse("the lift zero is gone with the EH encoder", r.sup.lift.zeroValid());
        assertTrue("the turret zero (CH) stays", r.sup.zero.valid());
        r.in.hub.ehLink = HubInputs.Link.LINK_OK;
        r.in.hub.ehBulkOk = true;
        r.loop();
        assertTrue("the settle loop is still stale", r.sup.eh.stale());
        assertEquals(0.0, r.out.lift.power, 0.0);
        boolean rezero = false;
        for (int k = 0; k < 10; k++) {
            r.loop();
            rezero |= r.sup.lift.state() == SuperState.Lift.REZERO;
        }
        assertTrue("REZERO after resume", rezero);
    }
}
