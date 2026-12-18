package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * AUTONOMY.md 4.3 and AUTO-PLANNER.md 4.2: the fill pmf of our up CELL starts at 5 POLLEN-equivalents (3 staged NECTAR),
 * moves by our volleys (POLLEN 1 eq, NECTAR 5/3 eq, each a hit with chance p), is conditioned on "no TIP" once the tags
 * would have seen one, resets on our TIP (the other side goes up), counts AUTO TIPs, and adds the partner's AUTO volley.
 */
public class HiveBeliefTest {
    private static double sum(HiveBelief h) {
        double s = 0.0;
        for (int b = 0; b < HiveBelief.BINS; b++) {
            s += h.pmf(b);
        }
        return s;
    }

    @Test
    public void theMatchStartsAtFiveEquivalents() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        assertEquals(1.0, h.pmf(HiveBelief.START_BIN), 0.0);
        assertEquals(5.0, h.meanEq(), 1e-12);
        assertTrue(h.ourUpIsAudience());
    }

    @Test
    public void volleysMoveTheTableAndKeepItAProbability() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 1.0, true);
        assertEquals(6.0, h.meanEq(), 1e-12);
        h.onOurBall(true, 0.5, 1.2, true);
        assertEquals(6.0 + 0.5 * 5.0 / 3.0, h.meanEq(), 1e-12);
        assertEquals(1.0, sum(h), 1e-12);
    }

    @Test
    public void noTipAfterTheConfirmWindowCutsTheTippingBins() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 1.0, true);
        h.onOurBall(false, 1.0, 1.1, true);
        h.onOurBall(false, 0.5, 1.2, true); // 7 or 8 eq
        assertEquals(7.5, h.meanEq(), 1e-9);
        h.tick(3.0, 0.02, true, 1.6, 0.0, true);
        assertEquals("8 eq tips, so it must be 7", 7.0, h.meanEq(), 1e-9);
        assertEquals(1.0, sum(h), 1e-12);
    }

    @Test
    public void noNoTipWhileMidTipOrUnwatchedInAuto() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 1.0, true);
        h.onOurBall(false, 1.0, 1.1, true);
        h.onOurBall(false, 0.5, 1.2, true); // 7 or 8 eq
        // the confirm window has closed, but the HIVE is mid-tip: a TIP may still be in progress
        h.setMidTip(true);
        h.tick(3.0, 0.02, true, 1.6, 0.0, true);
        assertEquals("not conditioned mid-tip", 7.5, h.meanEq(), 1e-9);
        // out of the window, but the tags do not watch the HIVE (AUTO): still nothing said
        h.setMidTip(false);
        h.tick(3.1, 0.02, true, 1.6, 0.0, false);
        assertEquals("not conditioned unwatched in AUTO", 7.5, h.meanEq(), 1e-9);
        // the tags watch, no TIP: now it is "no tip"
        h.tick(3.2, 0.02, true, 1.6, 0.0, true);
        assertEquals(7.0, h.meanEq(), 1e-9);
    }

    @Test
    public void ourTipResetsFlipsAndCountsAuto() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 20.0, true);
        h.onOurBall(false, 1.0, 20.2, true);
        h.onOurBall(false, 1.0, 20.4, true);
        h.onTip(true, true, 21.0, true);
        assertEquals(1L, h.allianceTips());
        assertEquals(1L, h.autoTips());
        assertFalse("the rear side is up now", h.ourUpIsAudience());
        assertEquals(0.0, h.meanEq(), 0.0);
        assertEquals("spill: our 3 POLLEN and the 3 staged NECTAR", 3.0, h.spillPollen(), 1e-12);
        assertEquals(3.0, h.spillNectar(), 1e-12);
        assertTrue(h.spillOurs());
        assertTrue(h.spillAudience());
    }

    @Test
    public void aLateAutoReleaseThatTipsInTeleopStillCountsAsAuto() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 29.0, true);
        h.onTip(true, true, 31.0, false);
        assertEquals(1L, h.autoTips());
    }

    @Test
    public void aTipAfterTheLastAutoVolleyFailedIsNotAuto() {
        // our last AUTO volley at 28 s does not tip: the confirm window closes on "no tip"
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onOurBall(false, 1.0, 28.0, true);
        h.tick(30.0, 0.02, true, 1.6, 0.0, true);
        // the partner tips our HIVE in TeleOp before we fire again
        h.onTip(true, true, 60.0, false);
        assertEquals(1L, h.allianceTips());
        assertEquals("a TeleOp TIP is not the late AUTO credit", 0L, h.autoTips());
        // a late AUTO release still awaited, but its TIP seen after the transition: not AUTO either
        HiveBelief g = new HiveBelief();
        g.reset(true);
        g.onOurBall(false, 1.0, 29.2, true);
        g.onTip(true, true, HiveBelief.TRANSITION_END_S + 1.0, false);
        assertEquals(0L, g.autoTips());
    }

    @Test
    public void theirTipIsASpillOnlyAndThePartnerVolleyLands() {
        HiveBelief h = new HiveBelief();
        h.reset(true);
        h.onTip(false, false, 10.0, true);
        assertEquals(0L, h.allianceTips());
        assertFalse(h.spillOurs());
        assertEquals(5.0, h.meanEq(), 0.0);

        HiveBelief p = new HiveBelief();
        p.reset(true);
        p.setPartner(PartnerPreset.P2_SHOOTS_FIRST);
        p.tick(1.0, 0.02, true, 1.6, 0.0, false);
        assertEquals(5.0, p.meanEq(), 0.0);
        p.tick(2.0, 0.02, true, 1.6, 0.0, false);
        assertEquals("4 POLLEN at 0.6 each", 5.0 + 4 * 0.6, p.meanEq(), 1e-9);
    }

    @Test
    public void theTipRampIsSevenToEight() {
        assertEquals(0.0, HiveBelief.pTip(20), 0.0);
        assertEquals(0.0, HiveBelief.pTip(21), 0.0);
        assertEquals(1.0 / 3.0, HiveBelief.pTip(22), 1e-12);
        assertEquals(1.0, HiveBelief.pTip(24), 0.0);
    }
}
