package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Before;
import org.junit.Test;

/** Few balls in view: where the planner looks, which FLOWER it pulls, how it routes, and when it shoots on the way. */
public class RulePlannerSearchTest {
    private RulePlanner rules;
    private WorldSnapshot w;

    @Before
    public void setUp() {
        rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
        rules.context(Alliance.RED, 100.0, null);
        w = new WorldSnapshot();
        w.xM = 0.9;
        w.yM = 1.8;
        w.tS = 100.0;
        w.ourUpIsAudience = true;
    }

    private void ball(double x, double y) {
        w.addBall(x, y, BallKind.POLLEN.ordinal(), 1.0, WorldView.SOURCE_SEEN);
    }

    private Task plan() {
        PlanResult out = new PlanResult();
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        return out.first;
    }

    @Test
    public void withNoBallsItGoesFromOneLookPointToTheNext() {
        Task a = plan();
        assertEquals(TaskKind.SCAN, a.kind);
        w.tS += 0.5;
        assertEquals("keeps its point on the way", a.targetId, plan().targetId);
        w.xM = a.xM;
        w.yM = a.yM;
        w.tS += 2.0;
        assertNotEquals(a.targetId, plan().targetId);
    }

    @Test
    public void afterATipItLooksUnderTheCellThatSpilled() {
        plan();
        w.ourUpIsAudience = false; // the audience CELL came down
        w.tS += 1.0;
        Task t = plan();
        assertEquals(TaskKind.SCAN, t.kind);
        assertEquals(1.0, t.xM, 1e-9);
        assertEquals(0.6, t.yM, 1e-9);
        assertTrue("faces the HIVE's audience side", t.headingRad > 0.0 && t.headingRad < 1.57);
    }

    @Test
    public void itPullsAFullFlowerOnceAndNeverBesideARobot() {
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            w.flowerPollen[f] = 4.0; // as TeleOp starts: all believed full
        }
        Task t = plan();
        assertEquals(TaskKind.FLOWER_PULL, t.kind);
        int first = t.targetId;
        assertTrue("ours were pulled in AUTO and nothing has checked them", first >= WorldView.FLOWER_THEIR_WALL);
        rules.flowerDone(first);
        int other = plan().targetId;
        assertNotEquals(first, other);
        w.robotCount = 1;
        w.robotX[0] = other == WorldView.FLOWER_THEIR_WALL ? 3.2 : 2.42;
        w.robotY[0] = other == WorldView.FLOWER_THEIR_WALL ? 2.42 : 0.4;
        w.robotR[0] = 0.3;
        assertNotEquals(TaskKind.FLOWER_PULL, plan().kind);
        w.robotCount = 0;
        rules.context(Alliance.RED, 65.0, null);
        assertNotEquals("the FLOWERs unlock too soon", TaskKind.FLOWER_PULL, plan().kind);
    }

    @Test
    public void itPullsOurOwnFlowerOnceItIsKnown() {
        w.flowerPollen[WorldView.FLOWER_OUR_REAR] = 4.0;
        assertNotEquals(TaskKind.FLOWER_PULL, plan().kind);
        rules.flowerChecked(WorldView.FLOWER_OUR_REAR, true);
        Task t = plan();
        assertEquals(TaskKind.FLOWER_PULL, t.kind);
        assertEquals(WorldView.FLOWER_OUR_REAR, t.targetId);
    }

    @Test
    public void itScoresFromTheSideOfTheNextCellOnlyWhenThatIsOutOfReachHere() {
        w.heldCount = 4;
        rules.aim(true, true, true, 100.0);
        rules.aim(true, true, true, 110.0);
        assertTrue("the audience side", plan().yM < 1.8);
        rules.aim(true, true, false, 110.0);
        rules.aim(true, true, false, 110.5);
        assertTrue("the rear side", plan().yM > 1.8);
        rules.aim(true, true, true, 111.0);
        assertTrue("and it stays with it on the way", plan().yM > 1.8);
        rules.aim(false, true, false, 112.0);
        w.ourUpIsAudience = false;
        assertTrue("the same CELL after the TIP", plan().yM > 1.8);
    }

    @Test
    public void withoutATagFixItLooksFromTheOtherSide() {
        w.heldCount = 4;
        rules.aim(true, false, true, 100.0);
        rules.lookFromOtherSide(100.0);
        rules.aim(true, false, true, 100.1);
        assertTrue(plan().yM > 1.8);
        rules.aim(true, false, true, 100.1 + RulePlanner.LOOK_OTHER_S);
        assertTrue(plan().yM < 1.8);
        rules.lookFromOtherSide(120.0);
        rules.lookFromOtherSide(123.0);
        rules.aim(true, false, true, 123.1);
        assertTrue("none there either: back to the believed side", plan().yM < 1.8);
    }

    @Test
    public void aRouteOfThreeBeatsACloserSingleBall() {
        w.xM = 0.9;
        w.yM = 0.6;
        ball(0.9, 1.6);
        ball(2.3, 0.6);
        ball(2.8, 0.7);
        ball(3.0, 1.2);
        Task t = plan();
        assertEquals(TaskKind.COLLECT_SEEN, t.kind);
        // one capture drive now lines up through several balls, so the group of three can start at any of them
        assertNotEquals("not the single ball", 0, t.targetId);
        assertTrue("the drive takes more than one of them", t.count >= 2);
    }

    @Test
    public void aGoodShotIsTakenOnTheWayToTheNextBall() {
        w.heldCount = 4;
        ball(0.7, 0.6); // at x 0.9 the approach is inside the official HIVE's keep-out (it is wider than the old one)
        assertFalse(plan().onTheMove);
        rules.shotGood(true);
        Task t = plan();
        assertEquals(TaskKind.SHOOT, t.kind);
        assertTrue(t.onTheMove);
        // the approach may turn to stay clear, so its distance from the ball is checked, not its y
        assertEquals("the approach pose of the ball", RulePlanner.APPROACH_M, Math.hypot(t.xM - 0.7, t.yM - 0.6), 1e-6);
    }

    @Test
    public void itShootsFromWhereItIsAtAnAngleToTheCell() {
        // 50 deg off the audience CELL's axis, 1.1 m out: no drive
        w.xM = 1.505 - 1.1 * StrictMath.sin(Math.toRadians(50));
        w.yM = 1.8288 - 0.397 - 1.1 * StrictMath.cos(Math.toRadians(50));
        w.heldCount = 4;
        Task t = plan();
        assertEquals(TaskKind.SHOOT, t.kind);
        assertEquals(w.xM, t.xM, 1e-9);
        assertEquals(w.yM, t.yM, 1e-9);
    }

    @Test
    public void fromOutsideTheSectorItDrivesToItsNearEdgeNotHeadOn() {
        w.xM = 0.35;
        w.yM = 1.0;
        w.heldCount = 4;
        Task t = plan();
        assertEquals(TaskKind.SHOOT, t.kind);
        assertTrue("near edge " + t.xM + ", " + t.yM, StrictMath.hypot(t.xM - w.xM, t.yM - w.yM) < 0.45);
    }
}
