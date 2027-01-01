package org.firstinspires.ftc.teamcode.auto.exec;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.Lanes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScorer;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.ShovelPose;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Before;
import org.junit.Test;

/**
 * The task executor, one test per task kind. The robot is moved to the goal by hand (a perfect drive), so each test
 * reads the phase machine alone.
 */
public class TaskExecutorTest {
    final PlannerConfig cfg = PlannerConfig.defaults();
    final TaskExecutor ex = new TaskExecutor(cfg);
    final Inputs in = new Inputs();
    final RobotState s = new RobotState();
    final LoopContext ctx = new LoopContext();
    final Requests req = new Requests();
    final DriveGoal goal = new DriveGoal();
    final WorldSnapshot snap = new WorldSnapshot();
    final Task t = new Task();

    @Before
    public void setUp() {
        snap.clearToStart();
        snap.partnerPreset = 6;
        ex.bind(snap, false);
        ctx.dtS = 0.01;
        s.xM = PlanField.START_X;
        s.yM = PlanField.START_Y;
        s.headingRad = PlanField.START_H;
        s.sup.heldCount = 4;
        s.sup.countKnown = true;
    }

    TaskExecution.Status tick() {
        req.clear();
        ctx.tS += ctx.dtS;
        return ex.tick(in, s, ctx, req, goal);
    }

    /** Ticks with the robot snapped onto the drive goal each loop, up to {@code n} loops or the task's end. */
    TaskExecution.Status drive(int n) {
        TaskExecution.Status st = TaskExecution.Status.RUNNING;
        for (int i = 0; i < n && st == TaskExecution.Status.RUNNING; i++) {
            st = tick();
            if (goal.mode == DriveGoal.MODE_POSE) {
                s.xM = goal.goalXM;
                s.yM = goal.goalYM;
                s.headingRad = goal.goalHeadingRad;
            }
        }
        return st;
    }

    /** Drives until the tree reaches its action phase (or ends). */
    void untilAction(int n) {
        for (int i = 0; i < n && ex.phase() == 0 && ex.status() == TaskExecution.Status.RUNNING; i++) {
            drive(1);
        }
    }

    void task(TaskKind k, int target, double x, double y, double h) {
        t.clear();
        t.kind = k;
        t.targetId = target;
        t.xM = x;
        t.yM = y;
        t.headingRad = h;
        ex.start(t);
    }

    @Test
    public void shootDrivesToTheSpotHoldingFireThenFiresTheCount() {
        s.xM = 0.4; // no shot from here
        s.yM = 1.2;
        task(TaskKind.SHOOT, PlanField.SPOT_A2, PlanField.spotX(PlanField.SPOT_A2), PlanField.spotY(PlanField.SPOT_A2),
                PlanField.spotH(PlanField.SPOT_A2));
        t.count = 3;
        ex.start(t);
        tick();
        assertEquals(Goal.SCORE, req.goal());
        assertEquals(FireMode.AUTO_SCORE, req.fireMode);
        assertTrue("no shot on the leg", req.holdFire);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
        assertEquals(TaskKind.SHOOT.ordinal(), goal.taskKind);
        untilAction(400);
        assertEquals("at the spot: firing", 1, ex.phase());
        tick();
        assertTrue(req.fireAsked);
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
        for (int k = 0; k < 3; k++) {
            s.sup.ballFired = true;
            s.sup.heldCount--;
            tick();
            s.sup.ballFired = false;
        }
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void shootStopsAtAGoodShotOnTheWay() {
        task(TaskKind.SHOOT, PlanField.SPOT_FR_PRE, PlanField.spotX(PlanField.SPOT_FR_PRE),
                PlanField.spotY(PlanField.SPOT_FR_PRE), PlanField.spotH(PlanField.SPOT_FR_PRE));
        s.xM = 0.8;
        s.yM = 2.8;
        s.headingRad = Math.PI / 2.0;
        tick();
        assertEquals("outside the cone: still driving", DriveGoal.MODE_POSE, goal.mode);
        assertTrue(req.holdFire);
        s.xM = 1.1;
        s.yM = 3.1;
        tick();
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
        assertTrue(req.fireAsked);
    }

    @Test
    public void loadingRowIsTakenFrontOnAndItsVolleyOutlastsAShortCount() {
        double[] ys = {2.61, 2.69, 2.76, 2.83, 2.3}; // four in one mouth width, one apart
        snap.ballCount = ys.length;
        for (int i = 0; i < ys.length; i++) {
            snap.ballX[i] = 0.036;
            snap.ballY[i] = ys[i];
            snap.ballKind[i] = 0;
        }
        s.sup.heldCount = 0;
        snap.partnerPreset = 7; // alone: a donor's row is another lane
        task(TaskKind.COLLECT_LANE, Lanes.LOADING_ROW, Double.NaN, Double.NaN, Double.NaN);
        assertEquals(TaskExecution.Status.SUCCEEDED, drive(1500));
        assertEquals("the middle of the four", 2.7225, s.yM, 0.01);
        assertEquals(Math.PI, Math.abs(s.headingRad), 1e-6);
        task(TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN);
        t.count = 4;
        ex.start(t);
        tick();
        assertEquals("a count of 0 is not trusted at once", TaskExecution.Status.RUNNING, tick());
        for (int i = 0; i < 60; i++) {
            tick();
        }
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void theFirstTipsNectarIsTakenOffTheAudienceWallAndShotAsNectar() {
        s.sup.heldCount = 0;
        task(TaskKind.COLLECT_LANE, Lanes.SPILL_ROW, Double.NaN, Double.NaN, Double.NaN);
        assertEquals(TaskExecution.Status.SUCCEEDED, drive(1500));
        assertEquals("front on to the wall", -Math.PI / 2.0, s.headingRad, 0.05);
        assertTrue("an untyped ball from there is a NECTAR", req.ownNectar);
        task(TaskKind.SHOOT, PlanField.SPOT_A2, s.xM, s.yM, s.headingRad);
        tick();
        assertTrue(req.ownNectar);
        assertTrue("from the low height", req.liftLow);
    }

    @Test
    public void shootHereFiresWithoutMovingAndARefusedShotFails() {
        task(TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN);
        tick();
        assertEquals(1, ex.phase());
        assertTrue(req.fireAsked);
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
        int loops = (int) ((cfg.shotRefuseS + cfg.spinupS) / ctx.dtS) + 5;
        for (int i = 0; i < loops && ex.status() == TaskExecution.Status.RUNNING; i++) {
            tick();
        }
        assertEquals("nothing left the robot: FAILED", TaskExecution.Status.FAILED, ex.status());
    }

    /** One ball counted twice past a hole: the empty feed ends the volley, and the count stays for the index machine. */
    @Test
    public void anEmptyFeedEndsTheVolleyAndKeepsTheCount() {
        task(TaskKind.SHOOT, PlanField.SPOT_HERE, Double.NaN, Double.NaN, Double.NaN);
        s.sup.heldCount = 1;
        tick();
        s.sup.fire = SuperState.Fire.FEED_ONE;
        assertEquals(TaskExecution.Status.RUNNING, tick());
        s.sup.fire = SuperState.Fire.RECOVER;
        assertEquals(TaskExecution.Status.SUCCEEDED, tick());
        assertEquals(1, s.sup.heldCount);
    }

    @Test
    public void shootIntoParkFiresOnTheLegAndAsksParkOnArrival() {
        task(TaskKind.SHOOT, TaskScorer.SHOT_INTO_PARK + 1, PlanField.parkX(1), PlanField.parkY(1), PlanField.parkH(1));
        t.onTheMove = true;
        ex.start(t);
        tick();
        assertTrue("fires while it drives", req.fireAsked);
        drive(400);
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
        assertEquals(Goal.PARK, req.goal());
    }

    @Test
    public void collectGardenSweepsTheLaneWithTheIntakeOn() {
        s.sup.heldCount = 0;
        task(TaskKind.COLLECT_GARDEN, Lanes.GARDEN, PlanField.GARDEN_END_X, PlanField.GARDEN_END_Y, PlanField.GARDEN_H);
        tick();
        assertEquals("no intake on the leg", Goal.IDLE, req.goal());
        drive(400);
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
        assertEquals(PlanField.GARDEN_END_X, s.xM, 1e-9);
    }

    @Test
    public void collectStopsWhenFull() {
        s.sup.heldCount = 0;
        task(TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN);
        untilAction(400);
        assertEquals("sweeping", 1, ex.phase());
        tick();
        assertEquals(Goal.COLLECT, req.goal());
        assertEquals(Requests.Source.AUTO, req.goalSource());
        s.sup.heldCount = 4;
        tick();
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void collectSeenDrivesOntoTheBallAndEndsOnACountRise() {
        s.sup.heldCount = 1;
        task(TaskKind.COLLECT_SEEN, 0, 1.0, 1.0, 0.0);
        untilAction(400);
        tick();
        assertEquals(1, ex.phase());
        assertEquals(Goal.COLLECT, req.goal());
        s.sup.heldCount = 2;
        tick();
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void aVolleyLeavesTheSpotOnceTheNextCellIsDueAndNotInReach() {
        task(TaskKind.SHOOT, PlanField.SPOT_A2, PlanField.spotX(PlanField.SPOT_A2), PlanField.spotY(PlanField.SPOT_A2),
                PlanField.spotH(PlanField.SPOT_A2));
        t.count = 4;
        ex.start(t);
        untilAction(400);
        s.sup.ballFired = true;
        s.sup.heldCount = 3;
        tick();
        s.sup.ballFired = false;
        assertEquals(TaskExecution.Status.RUNNING, tick());
        s.shot.nextCell = true;
        s.shot.feasible = false;
        tick();
        assertEquals("the pre-loads all go", TaskExecution.Status.RUNNING, tick());
        s.sup.launchCount = 4;
        tick();
        assertEquals("no wait for the 4th", TaskExecution.Status.SUCCEEDED, tick());
    }

    @Test
    public void aBlockedLegFailsSoonInsteadOfWaitingForItsTimeout() {
        s.sup.heldCount = 0;
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        task(TaskKind.FLOWER_PULL, 0, Double.NaN, Double.NaN, Double.NaN);
        for (int i = 0; i < 180; i++) {
            assertEquals(TaskExecution.Status.RUNNING, tick());
        }
        for (int i = 0; i < 40; i++) {
            tick();
        }
        assertEquals(TaskExecution.Status.FAILED, ex.status());
    }

    @Test
    public void aPullWithABallAboardFailsAtOnce() {
        s.sup.heldCount = 1;
        s.sup.shovel = SuperState.Shovel.STOW;
        task(TaskKind.FLOWER_PULL, 1, Double.NaN, Double.NaN, Double.NaN);
        assertEquals(TaskExecution.Status.FAILED, tick());
    }

    @Test
    public void theShovelSwingsOutOnThePullLegButNotWhileItBacksOff() {
        s.sup.heldCount = 0;
        s.sup.shovel = SuperState.Shovel.BACK_OFF;
        task(TaskKind.FLOWER_PULL, 1, Double.NaN, Double.NaN, Double.NaN);
        tick();
        assertFalse(req.shovel == Requests.ShovelAsk.READY);
        s.sup.shovel = SuperState.Shovel.STOW;
        tick();
        assertFalse("not in the lane: it would reach the partner", req.shovel == Requests.ShovelAsk.READY);
        s.xM = 0.9;
        s.yM = 2.9;
        task(TaskKind.FLOWER_PULL, 1, Double.NaN, Double.NaN, Double.NaN);
        tick();
        tick();
        assertEquals(Requests.ShovelAsk.READY, req.shovel);
    }

    @Test
    public void flowerPullDocksWithThePullAskedUntilTheShovelIsBack() {
        s.sup.heldCount = 0;
        s.sup.pocketRight = SuperState.Pocket.EMPTY;
        task(TaskKind.FLOWER_PULL, 1, PlanField.preX(1), PlanField.preY(1), PlanField.dockH(1));
        untilAction(400);
        assertEquals("docking", 1, ex.phase());
        tick();
        assertEquals(Goal.FLOWER, req.goal());
        assertEquals(Requests.ShovelAsk.FLOWER_PULL, req.shovel);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
        assertEquals(TaskKind.FLOWER_PULL.ordinal(), goal.taskKind);
        assertEquals(PlanField.dockX(1), goal.goalXM, 1e-9);
        s.sup.shovel = SuperState.Shovel.DRAIN;
        tick();
        assertEquals(TaskExecution.Status.RUNNING, ex.status());
        s.sup.shovel = SuperState.Shovel.STOW;
        s.sup.heldCount = 4;
        tick();
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void aFireAllStopAtTheRearFlowerWaitsForTheShovel() {
        s.xM = PlanField.preX(1);
        s.yM = PlanField.preY(1);
        s.headingRad = PlanField.dockH(1);
        task(TaskKind.SHOOT, PlanField.SPOT_FR_PRE, PlanField.spotX(PlanField.SPOT_FR_PRE),
                PlanField.spotY(PlanField.SPOT_FR_PRE), PlanField.spotH(PlanField.SPOT_FR_PRE));
        t.count = 4;
        ex.start(t);
        tick();
        assertEquals(Requests.ShovelAsk.READY, req.shovel);
        assertTrue(req.holdFire);
        assertEquals("no nearer than the pre-dock yet", PlanField.preY(1), goal.goalYM, 1e-9);
        s.sup.shovel = SuperState.Shovel.SWEEP_OUT;
        s.sup.shovelPose = ShovelPose.INSERT;
        tick();
        assertEquals(PlanField.spotY(PlanField.SPOT_FR_PRE), goal.goalYM, 1e-9);
        untilAction(400);
        tick();
        assertTrue(req.fireAsked);
        assertEquals("out while it shoots", Requests.ShovelAsk.READY, req.shovel);
    }

    @Test
    public void aPullFiresFromTheDockWhileItDrainsAndLeavesWithTheShovelOut() {
        s.sup.heldCount = 0;
        s.sup.pocketRight = SuperState.Pocket.EMPTY;
        snap.ourUpIsAudience = false;
        task(TaskKind.FLOWER_PULL, 1, PlanField.preX(1), PlanField.preY(1), PlanField.dockH(1));
        untilAction(400);
        s.xM = PlanField.dockX(1);
        s.yM = PlanField.dockY(1);
        s.headingRad = PlanField.dockH(1);
        s.sup.shovel = SuperState.Shovel.DRAIN;
        s.sup.heldCount = 1;
        tick();
        assertEquals(Goal.SCORE, req.goal());
        assertEquals(Requests.ShovelAsk.PULL_AND_SHOOT, req.shovel);
        assertTrue(req.fireAsked);
        s.sup.shovel = SuperState.Shovel.BACK_OFF;
        tick();
        assertEquals("no back-out before the last shot", DriveGoal.MODE_HOLD, goal.mode);
        assertTrue(req.fireAsked);
        s.sup.heldCount = 0;
        for (int i = 0; i < 60; i++) {
            tick(); // the stack may be counted short: empty for a moment first
        }
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
        // the next leg goes straight out first, then to its goal
        task(TaskKind.FLOWER_PULL, 0, PlanField.preX(0), PlanField.preY(0), PlanField.dockH(0));
        tick();
        assertEquals(PlanField.dockX(1), goal.goalXM, 1e-9);
        assertEquals(PlanField.dockY(1) - TaskExecutor.UNDOCK_M, goal.goalYM, 1e-9);
        assertEquals(PlanField.dockH(1), goal.goalHeadingRad, 1e-9);
        s.sup.shovel = SuperState.Shovel.SWEEP_IN;
        tick();
        assertEquals("nose up past the donor", Math.PI / 2.0, goal.goalHeadingRad, 1e-9);
    }

    @Test
    public void parkDrivesToTheSpotAndSettles() {
        task(TaskKind.PARK, 0, PlanField.parkX(0), PlanField.parkY(0), PlanField.parkH(0));
        tick();
        assertEquals(Goal.PARK, req.goal());
        drive(600);
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
        assertEquals(PlanField.parkX(0), s.xM, 1e-9);
    }

    @Test
    public void waitForTipEndsWhenTheUpSideFlips() {
        task(TaskKind.WAIT_FOR_TIP, 0, Double.NaN, Double.NaN, Double.NaN);
        tick();
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
        snap.ourUpIsAudience = !snap.ourUpIsAudience;
        tick();
        assertEquals(TaskExecution.Status.SUCCEEDED, ex.status());
    }

    @Test
    public void yieldRelocalizeAndScanEndOnTheirTimers() {
        for (TaskKind k : new TaskKind[]{TaskKind.YIELD, TaskKind.RELOCALIZE, TaskKind.SCAN}) {
            task(k, 0, s.xM, s.yM, s.headingRad);
            TaskExecution.Status st = drive(500);
            assertEquals(k.name(), TaskExecution.Status.SUCCEEDED, st);
        }
    }

    @Test
    public void aLegAcrossTheHiveWalksTheDetourCorners() {
        s.xM = 0.6;
        s.yM = 0.6;
        s.headingRad = 0.0;
        task(TaskKind.PARK, 2, 2.4, 2.6, 0.0);
        tick();
        assertFalse("the first goal is a corner, not the far pose",
                Math.abs(goal.goalXM - 2.4) < 1e-6 && Math.abs(goal.goalYM - 2.6) < 1e-6);
        assertTrue(ex.distanceToGoal() > 1.0);
    }

    @Test
    public void blueTurnsEveryGoalHalfAField() {
        ex.bind(snap, true);
        double[] b = new double[3];
        FieldFrames.flip(PlanField.START_X, PlanField.START_Y, PlanField.START_H, b);
        s.xM = b[0];
        s.yM = b[1];
        s.headingRad = b[2];
        task(TaskKind.PARK, 0, PlanField.parkX(0), PlanField.parkY(0), PlanField.parkH(0));
        tick();
        FieldFrames.flip(goal.goalXM, goal.goalYM, goal.goalHeadingRad, b);
        assertTrue("the RED image of the goal is on RED's half", b[0] < PlanField.HALF_M);
        assertTrue("the field goal is on BLUE's half", goal.goalXM > PlanField.HALF_M);
    }

    @Test
    public void abortStopsAndHolds() {
        task(TaskKind.PARK, 0, PlanField.parkX(0), PlanField.parkY(0), PlanField.parkH(0));
        tick();
        ex.abort();
        assertEquals(TaskExecution.Status.ABORTED, ex.status());
        tick();
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
    }

    @Test
    public void tickAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        org.junit.Assume.assumeTrue(meter != null);
        Runnable work = () -> {
            for (int i = 0; i < 50; i++) {
                task(TaskKind.SHOOT, PlanField.SPOT_A2, PlanField.spotX(PlanField.SPOT_A2),
                        PlanField.spotY(PlanField.SPOT_A2), PlanField.spotH(PlanField.SPOT_A2));
                drive(60);
                task(TaskKind.COLLECT_LANE, Lanes.PARTNER_DROP, Double.NaN, Double.NaN, Double.NaN);
                drive(60);
                task(TaskKind.FLOWER_PULL, 0, PlanField.preX(0), PlanField.preY(0), PlanField.dockH(0));
                drive(60);
            }
        };
        for (int i = 0; i < 20; i++) {
            work.run();
        }
        long best = meter.steadyState(work, 6, null);
        assertEquals("executor bytes", 0, best);
    }
}
