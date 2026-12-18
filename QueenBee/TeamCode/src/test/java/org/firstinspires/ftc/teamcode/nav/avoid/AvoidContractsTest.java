package org.firstinspires.ftc.teamcode.nav.avoid;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.autonomy.DriverOverride;
import org.firstinspires.ftc.teamcode.nav.PathPlanner;
import org.firstinspires.ftc.teamcode.nav.PathRequest;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/**
 * Lane C placeholder (AUTONOMY.md 17): the navigation and autonomy contracts behave as written. Lane C replaces it with
 * the avoidance rule table, path-service, and override tests.
 */
public class AvoidContractsTest {
    @Test
    public void passLeavesTheCommandAlone() {
        AvoidResult r = new AvoidResult();
        LocalAvoider.PASS.filter(new RobotState(), new WorldTable(), 0.0, 0.4, -0.2, 0.1, r);
        assertEquals(0.4, r.vxMps, 0.0);
        assertEquals(-0.2, r.vyMps, 0.0);
        assertEquals(0.1, r.omegaRadPerS, 0.0);
        assertEquals(AvoidResult.CLEAR, r.reason);
    }

    @Test
    public void straightPlannerAnswersOnce() {
        PathPlanner p = new PathPlanner.Straight();
        PathRequest q = new PathRequest();
        q.seq = 3;
        q.goalXM = 1.4;
        p.request(q);
        PathResult r = new PathResult();
        assertTrue(p.poll(r));
        assertEquals(3, r.seq);
        assertEquals(1.0, r.durationS, 1e-9);
        assertFalse(p.poll(r));
    }

    @Test
    public void hardPushTakesOverAndIdleHandsBack() {
        DriverOverride o = new DriverOverride();
        double dt = 0.02;
        for (int i = 0; i < 10; i++) {
            o.update(0.9, dt, 0.8, 0.15, 1.0);
        }
        assertTrue(o.driverHasDrive());
        for (int i = 0; i < 60; i++) {
            o.update(0.0, dt, 0.8, 0.15, 1.0);
        }
        assertFalse(o.driverHasDrive());
    }
}
