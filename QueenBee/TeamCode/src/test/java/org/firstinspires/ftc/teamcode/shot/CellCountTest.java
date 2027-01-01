package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

public class CellCountTest {
    private static final double FLIGHT_S = 0.7;

    private static CellCount staged() {
        CellCount c = new CellCount();
        c.reset(CellCount.STAGED_THIRDS);
        c.update(0.0, true, false);
        return c;
    }

    @Test
    public void theFourPreloadsGoAsOneBurst() {
        CellCount c = staged();
        c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        c.fired(BallType.UNKNOWN, 1.3, FLIGHT_S);
        assertFalse(c.hold(1.3, false, 20.0));
        c.fired(BallType.POLLEN, 1.6, FLIGHT_S);
        assertFalse("the 4th goes with the rest", c.hold(1.9, false, 20.0));
        assertTrue("not once the burst is over", c.hold(1.6 + CellCount.BURST_S, false, 20.0));
        assertTrue("the turret goes to the CELL that is next", c.aimAtOther(1.6, true));
    }

    @Test
    public void withoutTagsATipIsBelievedOneBallLater() {
        CellCount c = staged();
        c.blind(true);
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.UNKNOWN, 1.0 + i, FLIGHT_S);
        }
        assertFalse("one of the eight may have missed", c.full() || c.tippedByCount(60.0));
        c.fired(BallType.POLLEN, 5.0, FLIGHT_S);
        assertFalse(c.tippedByCount(5.0 + CellCount.NEXT_CELL_S - 0.1));
        assertTrue(c.tippedByCount(5.0 + CellCount.NEXT_CELL_S));
    }

    @Test
    public void theNextOpModeStartsWithTheCountUnlessATipIsDue() {
        CellCount auto = staged();
        auto.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        CellCount tele = new CellCount();
        tele.reset(auto.carry());
        assertEquals(18, tele.thirds());
        auto.fired(BallType.POLLEN, 1.3, FLIGHT_S);
        auto.fired(BallType.POLLEN, 1.6, FLIGHT_S);
        assertEquals(-1, auto.carry());
    }

    @Test
    public void anUntypedBallThatMayFillItHolds() {
        CellCount c = staged();
        c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        c.fired(BallType.POLLEN, 1.3, FLIGHT_S);
        c.fired(BallType.UNKNOWN, 1.6, FLIGHT_S);
        assertTrue(c.full());
    }

    @Test
    public void anEmptyCellTakesEightPollenOrFiveNectar() {
        CellCount c = new CellCount();
        c.reset(-1);
        for (int i = 0; i < 8; i++) {
            assertFalse("ball " + i, c.full());
            c.fired(BallType.POLLEN, i, FLIGHT_S);
        }
        assertTrue(c.full());
        c.reset(-1);
        for (int i = 0; i < 5; i++) {
            assertFalse("ball " + i, c.full());
            c.fired(BallType.OWN_NECTAR, i, FLIGHT_S);
        }
        assertTrue(c.full());
    }

    @Test
    public void withoutATipOneMoreBallIsAllowedAndThenItHoldsAgain() {
        CellCount c = staged();
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        }
        double showsBy = 1.0 + HiveModel.TIP_WAIT_S;
        c.update(showsBy - 0.05, true, false);
        assertTrue(c.hold(showsBy - 0.05, false, 20.0));
        c.update(showsBy + 0.01, true, false);
        assertFalse(c.hold(showsBy + 0.01, false, 20.0));
        c.fired(BallType.POLLEN, 7.0, FLIGHT_S);
        c.update(7.02, true, false);
        assertTrue("one ball only", c.hold(7.02, false, 20.0));
    }

    /** At its tipping weight the HIVE creeps for 4 s before it swings: no ball into that CELL, and one TIP. */
    @Test
    public void aCreepingCellGetsNoBall() {
        HiveModel m = new HiveModel();
        int red = TagMap.HIVE_RED;
        CellCount c = staged();
        for (int k = 0; k < 10; k++) {
            m.reportFit(red, HiveModel.FIT_AUD_UP, k * 50_000_000L);
        }
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.POLLEN, 0.5, FLIGHT_S);
        }
        for (double t = 0.5; t < 8.0; t += 0.05) {
            long ns = (long) (t * 1e9);
            int fit = t < 5.0 ? HiveModel.FIT_AUD_UP : t < 5.8 ? HiveModel.FIT_NEITHER : HiveModel.FIT_REAR_UP;
            m.reportFit(red, fit, ns);
            c.update(t, m.audUp(red), m.midTip(red, ns), t - m.seenAgeS(red, ns));
            if (m.audUp(red) && t > 0.5 + CellCount.BURST_S) { // the pre-loads go as one burst
                assertTrue("held at " + t, c.hold(t, false, 20.0));
            }
        }
        assertEquals(1L, m.tips(red));
        assertEquals(0, c.thirds());
    }

    @Test
    public void aTipThatIsLateIsWaitedForAtItsOwnCell() {
        CellCount c = staged();
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        }
        c.update(4.0, true, false);
        assertTrue("no ball yet", c.hold(4.0, false, 20.0));
        assertFalse("but the other CELL may never come up", c.aimAtOther(4.0, true));
    }

    @Test
    public void tagsSeenOnlyBeforeTheShotDoNotSayNoTip() {
        CellCount c = staged();
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        }
        c.update(8.0, true, false, 0.9);
        assertTrue(c.full());
        c.update(1.1 + 2.0 * HiveModel.TIP_WAIT_S, true, false, 0.9);
        assertFalse("but it does not wait forever", c.full());
    }

    @Test
    public void aSwingKeepsTheHoldAndTheTipStartsAnEmptyCell() {
        CellCount c = staged();
        for (int i = 0; i < 3; i++) {
            c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        }
        c.update(3.0, true, true);
        c.update(5.0, true, true);
        assertTrue("a slow swing does not release a ball", c.full());
        c.update(5.1, false, true);
        assertEquals(0, c.thirds());
        assertTrue(c.flipped());
        assertFalse("the CELL now up is the target", c.aimAtOther(6.0, false));
        c.update(6.1, false, false);
        assertFalse(c.flipped());
    }

    @Test
    public void onlyALastingSwingMovesTheAim() {
        CellCount c = staged();
        c.update(1.0, true, true);
        assertFalse("one bad frame", c.aimAtOther(1.1, false));
        assertTrue(c.aimAtOther(1.0 + CellCount.SWING_SURE_S + 0.01, false));
    }

    @Test
    public void onlyTheEndOfTeleopReleasesAHeldBall() {
        CellCount c = staged();
        for (int i = 0; i < 4; i++) {
            c.fired(BallType.POLLEN, 10.0, FLIGHT_S);
        }
        assertTrue("another CELL comes up in time", c.hold(10.2, true, 10.0));
        assertFalse("none does", c.hold(10.2, true, 2.0));
        assertTrue("balls held at the end of AUTO count in TELEOP", c.hold(10.2, false, 2.0));
    }

    @Test
    public void aBallMayTipFromSevenPollenOrIntoAnUnknownCell() {
        CellCount c = staged(); // 5 POLLEN equivalents
        c.fired(BallType.POLLEN, 1.0, FLIGHT_S);
        assertFalse(c.mayTip());
        c.fired(BallType.POLLEN, 1.3, FLIGHT_S);
        assertTrue(c.mayTip());
        c.reset(-1);
        assertTrue("balls from AUTO may be in it", c.mayTip());
        c.update(1.0, true, false);
        c.update(2.0, false, true);
        assertFalse("the CELL now up is empty", c.mayTip());
    }
}
