package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * AUTONOMY.md 4.4: FLOWER beliefs from our S2 pulls (exact), the partner preset (P0 discounts our two, P3 claims our wall
 * FLOWER at 14 s), robot dwell at a retrieval side in TeleOp (halves the mean), staleness, and camera checks (override).
 * Relative indices map to the static map by alliance (a half turn).
 */
public class FlowerBeliefTest {
    @Test
    public void ourPullsAreExact() {
        FlowerBelief f = new FlowerBelief();
        f.reset(true, PartnerPreset.P1_LEAVE_PARK, 0.7);
        int w = WorldView.FLOWER_OUR_WALL;
        assertEquals(FlowerState.FULL, f.state(w));
        f.onOurPull(w, 5.0);
        assertEquals(FlowerState.PARTIAL, f.state(w));
        assertEquals(3.0, f.pollenMean(w), 0.0);
        for (int k = 0; k < 3; k++) {
            f.onOurPull(w, 6.0);
        }
        assertEquals(FlowerState.RELEASED, f.state(w));
        assertEquals(0.0, f.pollenMean(w), 0.0);
    }

    @Test
    public void p0DiscountsOurTwoAndP3ClaimsTheWallFlower() {
        FlowerBelief f = new FlowerBelief();
        f.reset(true, PartnerPreset.P0_UNKNOWN, 0.7);
        assertEquals(2.8, f.pollenMean(WorldView.FLOWER_OUR_WALL), 1e-12);
        assertEquals(2.8, f.pollenMean(WorldView.FLOWER_OUR_REAR), 1e-12);
        assertEquals(4.0, f.pollenMean(WorldView.FLOWER_THEIR_WALL), 0.0);

        FlowerBelief g = new FlowerBelief();
        g.reset(true, PartnerPreset.P3_TIPS_THEN_FLOWER, 0.7);
        g.tick(13.9, 0.02, true, null, 2.0, 30.0, 0.1);
        assertEquals(FlowerState.FULL, g.state(WorldView.FLOWER_OUR_WALL));
        g.tick(14.0, 0.02, true, null, 2.0, 30.0, 0.1);
        assertEquals(FlowerState.UNKNOWN, g.state(WorldView.FLOWER_OUR_WALL));
        assertEquals(0.4, g.pollenMean(WorldView.FLOWER_OUR_WALL), 1e-12);
    }

    @Test
    public void aRobotDwellingAtTheRetrievalSideHalvesTheMean() {
        FlowerBelief f = new FlowerBelief();
        f.reset(true, PartnerPreset.P1_LEAVE_PARK, 0.7);
        int their = WorldView.FLOWER_THEIR_WALL;
        int fi = f.fieldIndex(their);
        WorldTable robots = new WorldTable();
        robots.robotCount = 1;
        robots.robotX[0] = org.firstinspires.ftc.teamcode.perception.StaticMap.flowerX(fi) - FlowerBelief.ACCESS_OUT_M;
        robots.robotY[0] = org.firstinspires.ftc.teamcode.perception.StaticMap.flowerY(fi);
        robots.robotRadius[0] = 0.3;
        double t = 40.0;
        for (int k = 0; k < 99; k++) {
            f.tick(t, 0.02, false, robots, 1.99, 30.0, 0.1);
            t += 0.02;
        }
        assertEquals(4.0, f.pollenMean(their), 0.0);
        f.tick(t, 0.02, false, robots, 1.99, 30.0, 0.1);
        assertEquals(2.0, f.pollenMean(their), 1e-12);
        assertEquals(FlowerState.UNKNOWN, f.state(their));
    }

    @Test
    public void aCheckOverridesAndGoesStale() {
        FlowerBelief f = new FlowerBelief();
        f.reset(false, PartnerPreset.P1_LEAVE_PARK, 0.7);
        int r = WorldView.FLOWER_OUR_REAR;
        f.onCheck(r, 1, 50.0);
        assertEquals(FlowerState.PARTIAL, f.state(r));
        f.tick(52.0, 0.02, false, null, 2.0, 30.0, 0.1);
        assertTrue(f.fresh(r));
        f.tick(56.0, 0.02, false, null, 2.0, 30.0, 0.1);
        assertFalse(f.fresh(r));
        f.tick(81.0, 0.02, false, null, 2.0, 30.0, 0.1);
        assertEquals(FlowerState.UNKNOWN, f.state(r));
        f.onCheck(r, 0, 82.0);
        assertEquals(FlowerState.RELEASED, f.state(r));
    }

    @Test
    public void indicesFollowTheAlliance() {
        FlowerBelief f = new FlowerBelief();
        f.reset(true, PartnerPreset.P1_LEAVE_PARK, 0.7);
        assertEquals(0, f.fieldIndex(WorldView.FLOWER_OUR_WALL));
        assertEquals(1, f.fieldIndex(WorldView.FLOWER_OUR_REAR));
        f.reset(false, PartnerPreset.P1_LEAVE_PARK, 0.7);
        assertEquals(2, f.fieldIndex(WorldView.FLOWER_OUR_WALL));
        assertEquals(3, f.fieldIndex(WorldView.FLOWER_OUR_REAR));
        assertEquals(WorldView.FLOWER_THEIR_WALL, f.relativeIndex(0));
    }
}
