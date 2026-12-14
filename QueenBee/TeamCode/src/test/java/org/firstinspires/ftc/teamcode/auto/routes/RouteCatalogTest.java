package org.firstinspires.ftc.teamcode.auto.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.exec.AutoActions;
import org.firstinspires.ftc.teamcode.auto.exec.RoutePicker;
import org.firstinspires.ftc.teamcode.auto.exec.RouteRunner;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.junit.Test;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** The AUTO route library: placeholder routes, BLUE half turn, the runner, and the GARDEN G407 check. */
public class RouteCatalogTest {
    @Test
    public void fivePlaceholderRoutesWithUniqueIds() {
        List<AutoRoute> all = RouteCatalog.all();
        assertEquals(5, all.size());
        Set<String> ids = new HashSet<>();
        for (AutoRoute r : all) {
            assertTrue(ids.add(r.id()));
            assertTrue(r.placeholder());
            assertEquals(StepKind.START, r.step(0).kind());
            assertEquals(StepKind.PARK, r.step(r.size() - 1).kind());
            assertNotNull(RouteCatalog.byId(r.id()));
        }
    }

    @Test
    public void theMainRouteCoversTwoTipsGardenFlowerAndPark() {
        AutoRoute r = RouteCatalog.byId(RouteCatalog.TWO_TIPS_GARDEN_FLOWER_PARK);
        assertTrue(r.has(StepKind.INTAKE));
        assertTrue(r.has(StepKind.FLOWER));
        assertTrue(r.has(StepKind.LIFT));
        int shots = 0;
        for (Step s : r.steps()) {
            if (s.kind() == StepKind.SHOOT) {
                shots++;
            }
        }
        assertTrue(shots >= 2);
        assertFalse(RouteCatalog.byId(RouteCatalog.LEAVE_PARK).has(StepKind.SHOOT));
    }

    @Test
    public void gardenMatchesTheAutosDraftSquareOnApproach() {
        // autos-draft R1: left side on the audience wall, facing the red wall (heading 180); the corner touches both walls.
        double wall = FieldPoints.CONTACT_IN;
        assertEquals(180.0, Math.abs(RouteCatalog.GARDEN_CORNER.headingDegrees()), 1e-9);
        assertEquals(wall, RouteCatalog.GARDEN_CORNER.x, 0.1);
        assertEquals(wall, RouteCatalog.GARDEN_CORNER.y, 0.1);
        assertEquals(21.0, RouteCatalog.GARDEN_LINEUP.x, 1e-9);
        assertEquals(wall, RouteCatalog.GARDEN_LINEUP.y, 0.1);
        assertEquals(180.0, Math.abs(RouteCatalog.GARDEN_LINEUP.headingDegrees()), 1e-9);
        // The intake step aims past the corner into both walls, so the drive pushes forward (-x) and left (-y).
        AutoRoute r = RouteCatalog.byId(RouteCatalog.TWO_TIPS_GARDEN_FLOWER_PARK);
        Step garden = null;
        for (Step s : r.steps()) {
            if (s.kind() == StepKind.INTAKE) {
                garden = s;
            }
        }
        assertNotNull(garden);
        Pose2 push = garden.pose();
        assertTrue(push.x < RouteCatalog.GARDEN_CORNER.x - 1.0);
        assertTrue(push.y < RouteCatalog.GARDEN_CORNER.y - 1.0);
        Pose2 corner = RouteCatalog.GARDEN_CORNER;
        assertTrue(corner.forwardOf(push.x, push.y) > 0.0);
        assertTrue(corner.leftOf(push.x, push.y) > 0.0);
    }

    @Test
    public void blueIsAHalfTurnOfRed() {
        AutoRoute red = RouteCatalog.byId(RouteCatalog.SHOOT_LEAVE_PARK);
        AutoRoute blue = red.forAlliance(Alliance.BLUE);
        Pose2 a = red.startPose();
        Pose2 b = blue.startPose();
        assertEquals(FieldPoints.SIZE_IN - a.x, b.x, 1e-9);
        assertEquals(FieldPoints.SIZE_IN - a.y, b.y, 1e-9);
        assertEquals(Alliance.BLUE, blue.alliance());
    }

    @Test
    public void pickerCyclesRoutesAndAlliance() {
        RoutePicker p = new RoutePicker(RouteCatalog.all());
        p.update(true, false, false, false);
        assertEquals(4, p.index());
        p.update(false, true, false, true);
        assertEquals(0, p.index());
        assertEquals(Alliance.BLUE, p.alliance());
        assertEquals(Alliance.BLUE, p.chosen().alliance());
    }

    /** A robot that arrives at once and fires one ball per call. */
    private static final class FakeRobot implements AutoActions {
        int held = 4;
        int limit = 4;
        boolean fire;
        boolean intake;
        int drives;
        /** held when the tip model fired, or -1. */
        int heldAtTip = -1;
        int tips;

        @Override
        public Pose2 pose() {
            return new Pose2(0, 0, 0);
        }

        @Override
        public void driveTo(Pose2 target, double maxPower) {
            drives++;
        }

        @Override
        public boolean driveArrived() {
            return true;
        }

        @Override
        public void stopDrive() {
        }

        @Override
        public void setIntake(IntakeSource source, boolean on) {
            intake = on;
        }

        @Override
        public void setFlowerRun(boolean run, Pose2 seat) {
        }

        @Override
        public boolean flowerStowed() {
            return true;
        }

        @Override
        public void setFire(boolean held) {
            fire = held;
            if (held && this.held > 0) {
                this.held--;
                limit = this.held;
            }
        }

        @Override
        public boolean firing() {
            return false;
        }

        @Override
        public void setLift(boolean up) {
        }

        @Override
        public boolean liftAtTarget() {
            return true;
        }

        @Override
        public int held() {
            return held;
        }

        @Override
        public int limitCount() {
            return limit;
        }

        @Override
        public boolean gardenStartAllowed(int gardenLeft) {
            return limit + gardenLeft <= 4;
        }

        @Override
        public boolean tipSeen() {
            return false;
        }

        @Override
        public void onTipByShotCount() {
            tips++;
            heldAtTip = held;
        }
    }

    @Test
    public void theTipModelFiresOnTheTippingShotOfVolleyOne() {
        // autos-draft R1: TIP 1 on ball 3 of the pre-load volley; the robot then swaps its HIVE state (QueenBee.onTipByShotCount).
        AutoRoute r = RouteCatalog.byId(RouteCatalog.SHOOT_LEAVE_PARK);
        assertEquals(3, r.step(1).tipShots());
        FakeRobot robot = new FakeRobot();
        RouteRunner run = new RouteRunner(r, robot);
        double t = 0;
        while (!run.done() && t < 30) {
            run.update(t);
            t += 0.02;
        }
        assertEquals(1, robot.tips);
        assertEquals(1, robot.heldAtTip);  // 4 pre-loads, 3 fired
        // Volley 2 of the main route does not tip; volleys 1 and 3 do.
        AutoRoute main = RouteCatalog.byId(RouteCatalog.TWO_TIPS_GARDEN_FLOWER_PARK);
        int tipping = 0;
        for (Step s : main.steps()) {
            if (s.kind() == StepKind.SHOOT && s.tipShots() > 0) {
                tipping++;
            }
        }
        assertEquals(2, tipping);
        assertEquals(3, main.forAlliance(Alliance.BLUE).step(1).tipShots());
    }

    @Test
    public void runnerFinishesShootLeavePark() {
        FakeRobot robot = new FakeRobot();
        RouteRunner run = new RouteRunner(RouteCatalog.byId(RouteCatalog.SHOOT_LEAVE_PARK), robot);
        double t = 0;
        while (!run.done() && t < 30) {
            run.update(t);
            t += 0.02;
        }
        assertTrue(run.done());
        assertEquals(-1, run.stepIndex());
        assertEquals(0, robot.held);
        assertFalse(robot.fire);
    }

    @Test
    public void gardenIsSkippedWhenItWouldMakeMoreThanFour() {
        FakeRobot robot = new FakeRobot();
        AutoRoute r = AutoRoute.builder("t").step(Step.start(new Pose2(0, 0, 0), "s"))
                .step(Step.intake(IntakeSource.GARDEN, new Pose2(1, 1, 0), 4, 2.0, "garden"))
                .step(Step.park(new Pose2(2, 2, 0), "park")).build();
        RouteRunner run = new RouteRunner(r, robot);
        run.update(0.0);
        run.update(0.02);
        assertTrue(run.note().contains("G407"));
        assertFalse(robot.intake);
    }
}
