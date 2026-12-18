package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The G409 spill fall keep-out's geometry (AUTO-PLANNER.md 5.2, AUTO-ROUTES.md 3). */
public class SpillFallZoneTest {
    @Test
    public void theKeepOutIsFortySixInchesAboutTheTippingCellForOneSecond() {
        assertEquals(46.0 * PlanField.M_PER_IN, SpillFallZone.RADIUS_M, 1e-12);
        assertEquals(1.0, SpillFallZone.FALL_S, 0.0);
        assertEquals(PlanField.AIM_X_M, SpillFallZone.centerX(), 0.0);
        assertTrue("audience CELL below the pivot plane", SpillFallZone.centerY(true) < PlanField.HALF_M);
        assertTrue("rear CELL above it", SpillFallZone.centerY(false) > PlanField.HALF_M);
    }

    @Test
    public void footprintDistanceIsZeroUnderTheRobotAndGrowsPastItsEdge() {
        assertEquals(0.0, SpillFallZone.footprintDistance(1.0, 1.0, 1.0, 1.0, 0.3), 0.0);
        // straight ahead of the front face
        assertEquals(0.10, SpillFallZone.footprintDistance(1.0 + SpillFallZone.HALF_X_M + 0.10, 1.0, 1.0, 1.0, 0.0),
                1e-12);
        // the same point with the robot turned a quarter: now beside it, past the side face
        assertEquals(0.10, SpillFallZone.footprintDistance(1.0, 1.0 + SpillFallZone.HALF_X_M + 0.10, 1.0, 1.0,
                StrictMath.PI / 2.0), 1e-12);
        // off a corner
        double d = SpillFallZone.footprintDistance(1.0 + SpillFallZone.HALF_X_M + 0.03,
                1.0 + SpillFallZone.HALF_Y_M + 0.04, 1.0, 1.0, 0.0);
        assertEquals(0.05, d, 1e-12);
    }

    @Test
    public void pathsThroughNearAndAwayFromTheKeepOut() {
        double cx = SpillFallZone.centerX();
        double cy = SpillFallZone.centerY(true);
        double r = SpillFallZone.RADIUS_M;
        // a move along a line just outside the keep-out (the front face 5 cm off the circle) stays clear
        double y = cy - r - SpillFallZone.HALF_X_M - 0.05;
        assertFalse(SpillFallZone.pathEnters(true, cx - 0.5, y, cx + 0.2, y, StrictMath.PI / 2.0));
        // the same move 30 cm closer crosses it
        assertTrue(SpillFallZone.pathEnters(true, cx - 0.5, y + 0.30, cx + 0.2, y + 0.30, StrictMath.PI / 2.0));
        // a robot standing inside does not move (no path), but any move it makes is inside
        assertFalse(SpillFallZone.pathEnters(true, cx - 0.3, cy - 0.7, cx - 0.3, cy - 0.7, 0.0));
        assertTrue(SpillFallZone.pathEnters(true, cx - 0.3, cy - 0.7, cx - 1.5, cy - 0.7, 0.0));
        // the rear CELL's keep-out is the mirror about the pivot plane
        assertFalse(SpillFallZone.footprintInside(false, cx - 0.3, cy - 0.7, 0.0));
        assertTrue(SpillFallZone.footprintInside(false, cx - 0.3, 2.0 * PlanField.HALF_M - (cy - 0.7), 0.0));
    }
}
