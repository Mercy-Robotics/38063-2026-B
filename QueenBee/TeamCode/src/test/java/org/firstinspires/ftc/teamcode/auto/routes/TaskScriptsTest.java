package org.firstinspires.ftc.teamcode.auto.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScorer;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.junit.Test;

/** The Mode 2 scripts and the AW node. */
public class TaskScriptsTest {
    private static final int SHOOT_AUD = 100;
    private static final int SHOOT_REAR = 101;

    @Test
public void theInitMenuOrderAndTheStarts() {
    String[] ids = {TaskScripts.THREE_TIP_WALL_SWEEP, TaskScripts.THREE_TIP_GARDEN_FIRST,
            TaskScripts.THREE_TIP_PARTNER_FIRST, TaskScripts.TWO_TIPS_GARDEN_FLOWER_PARK, TaskScripts.GARDEN_SHOOT_PARK,
            TaskScripts.FLOWER_SHOOT_PARK, TaskScripts.SHOOT_LEAVE_PARK, TaskScripts.LEAVE_PARK};
    assertEquals(ids.length, TaskScripts.all().size());
    Task t = new Task();
    for (int i = 0; i < ids.length; i++) {
        TaskScript s = TaskScripts.all().get(i);
        assertEquals(ids[i], s.id());
        assertSame(s, TaskScripts.byId(ids[i]));
        s.step(s.length() - 1, t);
        assertEquals(ids[i] + " ends parked", TaskKind.PARK, t.kind);
        Pose2 start = TaskScripts.startPoseIn(s);
        if (i < 3) {
            assertSame(FieldPoints.GL_START, start);
        } else {
            assertEquals("front on the audience wall", -Math.PI / 2.0, start.heading, 1e-9);
            assertEquals(FieldPoints.CONTACT_IN, start.y, 0.1);
        }
    }
    assertSame(FieldPoints.GL_START, TaskScripts.startPoseIn(null));
}

    @Test
    public void gardenFirstIsTheStudysOrder() {
        check(TaskScripts.byId(TaskScripts.THREE_TIP_GARDEN_FIRST), new int[][]{
                {SHOOT_AUD, PlanField.SPOT_GL},
                {TaskKind.COLLECT_GARDEN.ordinal(), Lanes.GARDEN},
                {SHOOT_REAR, PlanField.SPOT_FR_PRE},
                {TaskKind.FLOWER_PULL.ordinal(), 1},
                {SHOOT_REAR, PlanField.SPOT_FR_DOCK},
                {TaskKind.COLLECT_LANE.ordinal(), Lanes.PARTNER_DROP},
                {SHOOT_AUD, PlanField.SPOT_AW},
                {TaskKind.FLOWER_PULL.ordinal(), 0},
                {SHOOT_AUD, PlanField.SPOT_A2},
                {TaskKind.PARK.ordinal(), ParkSpots.LOW}});
    }

    @Test
    public void partnerFirstIsTheUsersOrder() {
        check(TaskScripts.byId(TaskScripts.THREE_TIP_PARTNER_FIRST), new int[][]{
                {SHOOT_AUD, PlanField.SPOT_GL},
                {TaskKind.COLLECT_LANE.ordinal(), Lanes.PARTNER_DROP},
                {SHOOT_REAR, PlanField.SPOT_FR_PRE},
                {TaskKind.FLOWER_PULL.ordinal(), 1},
                {SHOOT_REAR, PlanField.SPOT_FR_DOCK},
                {TaskKind.FLOWER_PULL.ordinal(), 0},
                {SHOOT_AUD, PlanField.SPOT_AW},
                {TaskKind.COLLECT_GARDEN.ordinal(), Lanes.GARDEN},
                {SHOOT_AUD, PlanField.SPOT_A2},
                {TaskKind.PARK.ordinal(), ParkSpots.LOW}});
    }

    /** Each step's kind and target; every SHOOT stops to shoot, fires every ball held, and sees its CELL. */
    private static void check(TaskScript s, int[][] want) {
        assertEquals(s.id(), want.length, s.length());
        Task t = new Task();
        for (int i = 0; i < want.length; i++) {
            s.step(i, t);
            String at = s.id() + " step " + (i + 1);
            if (want[i][0] >= SHOOT_AUD) {
                assertEquals(at, TaskKind.SHOOT, t.kind);
                assertEquals(at, want[i][1], t.targetId);
                assertFalse(at + " stops to shoot", t.onTheMove);
                assertEquals(at + " fires every ball held (no pause rule)", RuleGuards.MAX_CONTROL, t.count);
                boolean aud = want[i][0] == SHOOT_AUD;
                assertEquals(at, aud, PlanField.spotAudience(t.targetId));
                assertTrue(at + " sees its CELL",
                        PlanField.shotQuality(t.xM, t.yM, t.headingRad, aud) >= TaskScorer.MIN_QUALITY);
            } else {
                assertEquals(at, TaskKind.values()[want[i][0]], t.kind);
                assertEquals(at, want[i][1], t.targetId);
            }
        }
    }

    @Test
    public void awStandsOffTheAudienceWallInsideTheTeamCone() {
        double x = PlanField.spotX(PlanField.SPOT_AW);
        double y = PlanField.spotY(PlanField.SPOT_AW);
        double h = PlanField.spotH(PlanField.SPOT_AW);
        // the side clears a row of POLLEN against the audience wall
        double side = y - QbConfig.Size.EXTENT_LEFT_M;
        assertTrue("AW clears the wall row: " + side,
                side >= (FieldPoints.POLLEN_DIAMETER_IN + FieldPoints.SPILL_ROW_GAP_IN - 0.01) * PlanField.M_PER_IN);
        assertEquals("inside the team cone", 1.0, PlanField.shotQuality(x, y, h, true), 1e-9);
        assertTrue(x <= PlanField.CENTER_X_LIMIT_M);
        assertFalse(PlanField.inKeepOut(x, y));
        assertEquals("faces the red wall", StrictMath.PI, Math.abs(h), 1e-9);
        assertTrue("AW is a script node: not in the planner's menu", PlanField.SPOT_AW >= PlanField.PLANNER_SPOTS);
    }
}
