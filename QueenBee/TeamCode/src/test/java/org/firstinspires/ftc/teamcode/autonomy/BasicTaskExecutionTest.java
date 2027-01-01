package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

public class BasicTaskExecutionTest {
    private final BasicTaskExecution exec = new BasicTaskExecution();
    private final RobotState s = new RobotState();
    private final LoopContext ctx = new LoopContext();
    private final DriveGoal goal = new DriveGoal();

    private final org.firstinspires.ftc.teamcode.io.Inputs inputs = new org.firstinspires.ftc.teamcode.io.Inputs();

    private void start(TaskKind kind, double x, double y) {
        start(kind, x, y, false);
    }

    private void start(TaskKind kind, double x, double y, boolean onTheMove) {
        Task t = new Task();
        t.clear();
        t.onTheMove = onTheMove;
        t.kind = kind;
        t.xM = x;
        t.yM = y;
        t.headingRad = 0.0;
        exec.start(t);
    }

    private void tick(double tS) {
        inputs.limelight.connected = true;
        ctx.tS = tS;
        exec.tick(inputs, s, ctx, new Requests(), goal);
    }

    @Test
    public void aGoodShotStopsTheRobotWhereItIsAndTheNextTaskForgetsIt() {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.xM = 2.0;
        s.yM = 0.5;
        start(TaskKind.SHOOT, 0.8, 0.5);
        tick(0.0);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
        assertEquals(2.0, goal.goalXM, 1e-9);
        s.shot.feasible = false;
        s.xM = 3.0;
        start(TaskKind.SHOOT, 0.8, 0.5);
        tick(1.0);
        assertEquals("not back to the old stop", 0.8, goal.goalXM, 1e-9);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
    }

    @Test
    public void standingWithoutATagFixEndsTheShot() {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.fire.block(FireReason.NO_RECENT_FIX);
        start(TaskKind.SHOOT, 0.8, 0.5);
        tick(0.0);
        assertEquals("no stop for a shot that cannot go", DriveGoal.MODE_PATH, goal.mode);
        tick(0.9 * BasicTaskExecution.BLIND_GIVE_UP_S);
        assertEquals(TaskExecution.Status.RUNNING, exec.status());
        tick(1.1 * BasicTaskExecution.BLIND_GIVE_UP_S);
        assertEquals(TaskExecution.Status.FAILED, exec.status());
    }

    @Test
    public void onTheLineToABallTheCaptureStartsWithoutStopping() {
        s.xM = 1.0;
        s.yM = 1.0;
        start(TaskKind.COLLECT_SEEN, 1.5, 1.0);
        tick(0.0);
        tick(0.02);
        assertTrue("drives through the ball", goal.goalXM > 1.5);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
    }

    @Test
    public void onTheMoveItKeepsDrivingAndPlansAgainWhenTheShotIsLost() {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.xM = 2.0;
        s.yM = 0.5;
        start(TaskKind.SHOOT, 1.0, 0.5, true);
        tick(0.0);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        assertEquals(1.0, goal.goalXM, 1e-9);
        assertEquals(BasicTaskExecution.ROLL_CAP, goal.speedCap, 1e-9);
        s.shot.feasible = false;
        tick(0.1);
        assertEquals(TaskExecution.Status.RUNNING, exec.status());
        tick(0.5);
        assertEquals(TaskExecution.Status.SUCCEEDED, exec.status());
    }

    @Test
    public void aScanTurnsTheCameraWhileItDrives() {
        s.xM = 2.0;
        s.yM = 0.5;
        start(TaskKind.SCAN, 1.0, 0.5);
        tick(1.0);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        double left = goal.goalHeadingRad;
        start(TaskKind.SCAN, 1.0, 0.5);
        tick(3.0);
        assertEquals(1.0, goal.goalXM, 1e-9);
        assertTrue("swings to the other side", Math.abs(left - goal.goalHeadingRad) > 1.0);
    }

    @Test
    public void pastTheApproachPoseItSlidesOntoTheLine() {
        s.xM = 1.6;
        s.yM = 1.3;
        start(TaskKind.COLLECT_SEEN, 1.5, 1.0);
        tick(0.0);
        assertEquals("no backing out", 1.6, goal.goalXM, 1e-9);
        assertEquals(1.0, goal.goalYM, 1e-9);
    }

    @Test
    public void theCaptureRunsOnToTheLastBallOfItsLane() {
        s.sup.countKnown = true;
        s.xM = 1.0;
        s.yM = 1.0;
        Task t = new Task();
        t.kind = TaskKind.COLLECT_SEEN;
        t.xM = 1.5;
        t.yM = 1.0;
        t.count = 2;
        t.laneM = 0.5;
        exec.start(t);
        tick(0.0);
        tick(0.02);
        assertTrue("past the far ball", goal.goalXM > 1.5 + RulePlanner.APPROACH_M - 0.23 + 0.5);
        s.vxMPerS = 0.5;
        s.sup.heldCount = 1;
        tick(0.1);
        assertEquals("one more to come", TaskExecution.Status.RUNNING, exec.status());
        s.sup.heldCount = 2;
        tick(0.2);
        assertEquals(TaskExecution.Status.SUCCEEDED, exec.status());
    }

    @Test
    public void settledBesideTheLineTheCaptureStillStarts() {
        s.xM = 1.5 + BasicTaskExecution.PAST_M + 0.05; // the pose controller stops anywhere in its tolerance
        s.yM = 1.03;
        start(TaskKind.COLLECT_SEEN, 1.5, 1.0);
        tick(0.0);
        tick(0.02);
        assertTrue("drives at the ball", goal.goalXM > s.xM);
    }

    @Test
    public void withAGoodShotItRollsTowardTheNextPickupAndStandsWhereTheShotGetsLost() {
        s.sup.countKnown = true;
        s.sup.heldCount = 3;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.xM = 2.0;
        s.yM = 0.5;
        Task t = new Task();
        t.clear();
        t.kind = TaskKind.SHOOT;
        t.xM = 0.8;
        t.yM = 0.5;
        t.headingRad = 0.0;
        t.nextXM = 3.0;
        t.nextYM = 0.6;
        exec.start(t);
        tick(0.0);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        assertEquals(3.0, goal.goalXM, 1e-9);
        assertEquals(BasicTaskExecution.ROLL_CAP, goal.speedCap, 1e-9);
        s.shot.pMake = 0.5;
        s.xM = 2.1;
        tick(0.1);
        assertEquals("a short dip does not stop it", 3.0, goal.goalXM, 1e-9);
        tick(0.5);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
        assertEquals(2.1, goal.goalXM, 1e-9);
    }

    @Test
    public void whileItBrakesItAsksForTheAimOfItsStop() {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.xM = 2.0;
        s.yM = 0.5;
        s.vxMPerS = 0.4;
        start(TaskKind.SHOOT, 0.8, 0.5);
        inputs.limelight.connected = true;
        Requests req = new Requests();
        exec.tick(inputs, s, ctx, req, goal);
        assertTrue(req.ahead && req.aheadStop);
        assertEquals(goal.goalXM, req.aheadXM, 1e-9);
        s.vxMPerS = 0.2;
        req.clear();
        exec.tick(inputs, s, ctx, req, goal);
        assertEquals("where it really stops", 2.02, req.aheadXM, 1e-9);
    }
}
