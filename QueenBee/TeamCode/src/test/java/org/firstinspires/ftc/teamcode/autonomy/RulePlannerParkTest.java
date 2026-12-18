package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.RobotTracks;
import org.junit.Before;
import org.junit.Test;

/**
 * The alternate park spot (AUTONOMY-BENCHMARK.md 2 item 3): Pmid while it is free; a robot on it (or right beside it)
 * sends the PARK to the free one of Plow and Phigh; a spot a blocked PARK left stays out for
 * {@link RulePlanner#PARK_BLOCK_S}; the chosen spot is kept while it stays free.
 */
public class RulePlannerParkTest {
    private RulePlanner rules;
    private WorldSnapshot w;
    private final double[] pose = new double[3];

    @Before
    public void setUp() {
        rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots(null));
        rules.context(Alliance.RED, 20.0, 0.0, null, 0.0);
        rules.reset();
        w = new WorldSnapshot();
        w.xM = 1.2;
        w.yM = 2.4;
        w.tS = 100.0;
    }

    private void robotOn(int spot) {
        RulePlanner.parkPose(Alliance.RED, spot, pose);
        w.robotX[w.robotCount] = pose[0];
        w.robotY[w.robotCount] = pose[1];
        w.robotR[w.robotCount] = RobotTracks.ROBOT_RADIUS_M;
        w.robotCount++;
    }

    @Test
    public void midWhenFreeElseAFreeOneInTheZone() {
        rules.choosePark(w);
        assertEquals(ParkSpots.MID, rules.parkSpot());
        // the partner parked on Phigh: Pmid is right beside it (no room to drive in), Plow is free
        robotOn(ParkSpots.HIGH);
        assertTrue(rules.spotTaken(w, ParkSpots.MID));
        assertFalse(rules.spotTaken(w, ParkSpots.LOW));
        rules.choosePark(w);
        assertEquals(ParkSpots.LOW, rules.parkSpot());
        RulePlanner.parkPose(Alliance.RED, ParkSpots.LOW, pose);
        assertTrue("still in our LOADING ZONE", ParkSpots.partlyInZone(Alliance.RED, pose[0], pose[1]));
        // and the mirror case: a robot on Plow sends us to Phigh
        setUp();
        robotOn(ParkSpots.LOW);
        rules.choosePark(w);
        assertEquals(ParkSpots.HIGH, rules.parkSpot());
    }

    @Test
    public void aBlockedSpotStaysOutForItsHold() {
        rules.choosePark(w);
        rules.blockPark(ParkSpots.MID, w.tS);
        rules.choosePark(w);
        int alt = rules.parkSpot();
        assertTrue(alt != ParkSpots.MID);
        // the alternate is kept while free, also after the block ends
        w.tS += RulePlanner.PARK_BLOCK_S + 0.1;
        rules.choosePark(w);
        assertEquals("no switching back while the alternate stays free", alt, rules.parkSpot());
    }

    @Test
    public void everySpotTakenPicksTheBlockThatEndsFirst() {
        rules.choosePark(w);
        rules.blockPark(ParkSpots.MID, w.tS);
        rules.blockPark(ParkSpots.LOW, w.tS + 1.0);
        rules.blockPark(ParkSpots.HIGH, w.tS + 2.0);
        rules.choosePark(w);
        assertEquals(ParkSpots.MID, rules.parkSpot());
    }

    @Test
    public void aFarRobotTakesNoSpot() {
        RulePlanner.parkPose(Alliance.RED, ParkSpots.MID, pose);
        w.robotX[0] = pose[0] + 1.0;
        w.robotY[0] = pose[1];
        w.robotR[0] = RobotTracks.ROBOT_RADIUS_M;
        w.robotCount = 1;
        for (int spot = 0; spot < ParkSpots.COUNT; spot++) {
            assertFalse(rules.spotTaken(w, spot));
        }
    }

    @Test
    public void aBlockedParkMarksTheTasksOwnSpot() {
        // the spot a PARK task drives to is its own target (lane A's PARK, or one posted before choosePark moved)
        org.firstinspires.ftc.teamcode.auto.plan.Task t = new org.firstinspires.ftc.teamcode.auto.plan.Task();
        t.kind = org.firstinspires.ftc.teamcode.auto.plan.TaskKind.PARK;
        t.targetId = ParkSpots.HIGH;
        assertEquals(ParkSpots.HIGH, AutonomousTeleOp.parkSpotOf(t, ParkSpots.MID));
        t.targetId = -1;
        assertEquals("no spot index: the rule planner's spot", ParkSpots.MID, AutonomousTeleOp.parkSpotOf(t,
                ParkSpots.MID));
        t.targetId = ParkSpots.COUNT;
        assertEquals(ParkSpots.LOW, AutonomousTeleOp.parkSpotOf(t, ParkSpots.LOW));
        // a PARK posted to Pmid: blocking its own spot keeps choosePark off it
        t.targetId = ParkSpots.MID;
        assertEquals(ParkSpots.MID, rules.parkSpot());
        rules.blockPark(AutonomousTeleOp.parkSpotOf(t, ParkSpots.HIGH), w.tS);
        rules.choosePark(w);
        assertTrue("the blocked spot is not picked again at once", rules.parkSpot() != ParkSpots.MID);
    }
}
