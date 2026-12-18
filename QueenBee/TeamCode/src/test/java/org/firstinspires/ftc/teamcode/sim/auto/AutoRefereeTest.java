package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.junit.Test;

/** The AUTO referee's rules (manual 10.5; AUTONOMY.md 11.3), case by case. */
public class AutoRefereeTest {
    static final double LATE = 29.4;

    @Test
    public void leaveNeedsTheRobotOffEveryWall() {
        AutoReferee r = new AutoReferee(LATE);
        r.end(1.5, AutoReferee.HALF_Y + 0.001); // side on the audience wall
        assertFalse(r.left());
        r.end(1.0, 1.0);
        assertTrue(r.left());
        assertEquals(AutoReferee.LEAVE_PTS, r.ourPoints());
    }

    @Test
    public void parkNeedsPartOfTheRobotInTheLoadingZone() {
        AutoReferee r = new AutoReferee(LATE);
        r.end(PlanField.parkX(1), PlanField.parkY(1));
        assertTrue(r.parked());
        assertTrue("the park spots are off the wall", r.left());
        assertEquals(AutoReferee.LEAVE_PTS + AutoReferee.PARK_PTS, r.ourPoints());
        r.end(1.5, 1.0);
        assertFalse(r.parked());
    }

    @Test
    public void tipsCountByCompletionOrByTheLateRelease() {
        AutoReferee r = new AutoReferee(LATE);
        r.tip(3.0, 4.8); // in AUTO
        r.tip(29.2, 30.9); // released by 29.4, completes in the transition: the late credit
        r.tip(29.6, 31.3); // released too late
        r.tip(29.0, 39.0); // completes after the transition
        assertEquals(4, r.tips());
        assertEquals(2, r.autoTips());
        assertEquals(1, r.lateTips());
        r.end(1.0, 1.0);
        assertEquals(AutoReferee.LEAVE_PTS + 2 * AutoReferee.TIP_PTS, r.ourPoints());
    }

    @Test
    public void allianceAddsThePartnersLeaveAndPark() {
        AutoReferee r = new AutoReferee(LATE);
        r.partnerParks(true);
        r.end(PlanField.parkX(0), PlanField.parkY(0));
        assertEquals(r.ourPoints() + AutoReferee.LEAVE_PTS + AutoReferee.PARK_PTS, r.alliancePoints());
    }

    @Test
    public void g402CountsEachCrossingOfTheCenterLine() {
        AutoReferee r = new AutoReferee(LATE);
        r.pose(1.0, 0.5);
        r.pose(PlanField.HALF_M, 0.5);
        r.pose(PlanField.HALF_M + 0.1, 0.5);
        r.pose(1.0, 0.5);
        r.pose(PlanField.HALF_M, 0.5);
        assertEquals(2, r.g402());
    }

    @Test
    public void g407CountsAFifthBall() {
        AutoReferee r = new AutoReferee(LATE);
        r.held(4);
        assertEquals(0, r.g407());
        r.held(5);
        assertEquals(1, r.g407());
    }

    @Test
    public void g417CountsFrameContactAndShotsAtADownCell() {
        AutoReferee r = new AutoReferee(LATE);
        r.pose(PlanField.FRAME_X_MIN - AutoReferee.HALF_X - 0.05, PlanField.HALF_M);
        assertEquals(0, r.g417());
        r.pose(PlanField.FRAME_X_MIN - AutoReferee.HALF_X + 0.02, PlanField.HALF_M);
        r.pose(PlanField.FRAME_X_MIN - AutoReferee.HALF_X + 0.03, PlanField.HALF_M);
        assertEquals("one contact", 1, r.g417());
        r.shotAtDownCell();
        assertEquals(2, r.g417());
    }

    @Test
    public void theLateCreditMatters() {
        // a seeded match whose last TIP completes after 30 s still counts it (the sim's own timeline)
        AutoReferee r = new AutoReferee(LATE);
        r.tip(28.9, 30.6);
        assertEquals(1, r.autoTips());
        AutoReferee strict = new AutoReferee(0.0);
        strict.tip(28.9, 30.6);
        assertEquals(0, strict.autoTips());
    }

    @Test
    public void g409FlagsAMoveInsideTheFallKeepOutDuringTheWindow() {
        double cx = SpillFallZone.centerX();
        // inside the audience keep-out, outside the HIVE frame (below it)
        double y = PlanField.FRAME_Y_MIN - AutoReferee.HALF_Y - 0.10;
        double x = cx - 0.20;
        assertTrue(SpillFallZone.footprintInside(true, x, y, 0.0));
        AutoReferee r = new AutoReferee(LATE);
        r.fallWindow(5.0, 6.0, true);
        r.pose(4.9, x, y, 0.0);
        r.pose(5.2, x, y, 0.0); // standing where it shot: allowed
        r.pose(5.5, x, y, 0.0);
        assertEquals(0, r.g409());
        r.pose(5.7, x - 0.10, y, 0.0); // moves inside the keep-out during the window
        r.pose(5.8, x - 0.20, y, 0.0);
        assertEquals("one per window", 1, r.g409());
        r.pose(6.2, x - 0.40, y, 0.0); // after the window
        assertEquals(1, r.g409());
        // the rear CELL's keep-out does not reach the audience wall side
        double y2 = 0.6;
        assertTrue(SpillFallZone.footprintInside(true, x, y2, 0.0));
        assertFalse(SpillFallZone.footprintInside(false, x, y2, 0.0));
        r.fallWindow(10.0, 11.0, false);
        r.pose(9.9, x, y2, 0.0);
        r.pose(10.5, x - 0.3, y2, 0.0);
        assertEquals(1, r.g409());
        // a move far from the keep-out during a window is fine
        r.fallWindow(20.0, 21.0, true);
        assertFalse(SpillFallZone.footprintInside(true, 0.4, 0.3, 0.0));
        r.pose(19.9, 0.4, 0.3, 0.0);
        r.pose(20.5, 0.3, 0.3, 0.0);
        assertEquals(1, r.g409());
    }
}
