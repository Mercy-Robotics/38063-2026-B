package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.junit.Test;

/** FLOWER beliefs from our pulls, the partner preset, robots dwelling, staleness, and camera checks. */
public class FlowerBeliefTest {
    private static FlowerBelief belief(boolean red, PartnerPreset p) {
        FlowerBelief f = new FlowerBelief();
        f.reset(red, p);
        return f;
    }

    @Test
    public void ourPullsAreExact() {
        FlowerBelief f = belief(true, PartnerPreset.P1_LEAVE_PARK);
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
        FlowerBelief f = belief(true, PartnerPreset.P0_UNKNOWN);
        assertEquals(2.8, f.pollenMean(WorldView.FLOWER_OUR_WALL), 1e-12);
        assertEquals(2.8, f.pollenMean(WorldView.FLOWER_OUR_REAR), 1e-12);
        assertEquals(4.0, f.pollenMean(WorldView.FLOWER_THEIR_WALL), 0.0);

        FlowerBelief g = belief(true, PartnerPreset.P3_TIPS_THEN_FLOWER);
        g.tick(13.9, 0.02, true, null);
        assertEquals(FlowerState.FULL, g.state(WorldView.FLOWER_OUR_WALL));
        g.tick(14.0, 0.02, true, null);
        assertEquals(FlowerState.UNKNOWN, g.state(WorldView.FLOWER_OUR_WALL));
        assertEquals(0.4, g.pollenMean(WorldView.FLOWER_OUR_WALL), 1e-12);
    }

    @Test
    public void aRobotDwellingAtTheRetrievalSideHalvesTheMean() {
        FlowerBelief f = belief(true, PartnerPreset.P1_LEAVE_PARK);
        int their = WorldView.FLOWER_THEIR_WALL;
        int fi = f.fieldIndex(their);
        WorldTable robots = new WorldTable();
        robots.robotCount = 1;
        robots.robotX[0] = StaticMap.flowerX(fi) - FlowerBelief.ACCESS_OUT_M;
        robots.robotY[0] = StaticMap.flowerY(fi);
        robots.robotRadius[0] = 0.3;
        double t = 40.0;
        for (int k = 0; k < 99; k++) {
            f.tick(t, 0.02, false, robots);
            t += 0.02;
        }
        assertEquals("not dwelt 2 s yet", 4.0, f.pollenMean(their), 0.0);
        f.tick(t, 0.02, false, robots);
        f.tick(t + 0.02, 0.02, false, robots);
        assertEquals(2.0, f.pollenMean(their), 1e-12);
        assertEquals(FlowerState.UNKNOWN, f.state(their));
    }

    @Test
    public void aCheckOverridesAndGoesStale() {
        FlowerBelief f = belief(false, PartnerPreset.P1_LEAVE_PARK);
        int r = WorldView.FLOWER_OUR_REAR;
        f.onCheck(r, 1, 50.0);
        assertEquals(FlowerState.PARTIAL, f.state(r));
        f.tick(52.0, 0.02, false, null);
        assertTrue(f.fresh(r));
        f.tick(56.0, 0.02, false, null);
        assertFalse(f.fresh(r));
        f.tick(81.0, 0.02, false, null);
        assertEquals(FlowerState.UNKNOWN, f.state(r));
        f.onCheck(r, 0, 82.0);
        assertEquals(FlowerState.RELEASED, f.state(r));
    }

    @Test
    public void indicesFollowTheAlliance() {
        FlowerBelief f = belief(true, PartnerPreset.P1_LEAVE_PARK);
        assertEquals(0, f.fieldIndex(WorldView.FLOWER_OUR_WALL));
        assertEquals(1, f.fieldIndex(WorldView.FLOWER_OUR_REAR));
        f.reset(false, PartnerPreset.P1_LEAVE_PARK);
        assertEquals(2, f.fieldIndex(WorldView.FLOWER_OUR_WALL));
        assertEquals(3, f.fieldIndex(WorldView.FLOWER_OUR_REAR));
        assertEquals(WorldView.FLOWER_THEIR_WALL, f.relativeIndex(0));
    }
}
