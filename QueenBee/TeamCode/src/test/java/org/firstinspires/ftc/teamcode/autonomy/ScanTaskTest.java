package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.nav.LegGraph;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.teleop.TestView;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** SCAN drives only while the webcam sees, turns to face the place, and gives up a look it cannot make. */
public class ScanTaskTest {
    private final WorldTable world = new WorldTable();
    private TeleOpRig rig;
    private AutonomousTeleOp teleOp;

    /** AUTONOMOUS mode on a still, empty robot that knows of no ball. */
    private void start(double frameAgeS) {
        world.worldVersion = 1;
        world.frameAgeS = frameAgeS;
        TestView view = new TestView().setBoolean("Autonomy.ENABLED", true);
        rig = new TeleOpRig(org.firstinspires.ftc.teamcode.config.Bindings.OpMode.QB_TELEOP, view);
        WorldStep step = new WorldStep() {
            @Override
            public void update(Inputs in, RobotState state, LoopContext ctx) {
            }

            @Override
            public WorldView view() {
                return world;
            }
        };
        teleOp = new AutonomousTeleOp(rig.intent(), rig.prog.drive(), step, null,
                new RulePlanner(new LegGraph(view), new ShotSpots()), new BasicTaskExecution(),
                new NavDriveStep(view, new PathService()));
        rig.pose(1.2, 1.2, 0.0);
        rig.hold(0, GamepadInputs.RIGHT_BUMPER);
        for (int i = 0; i < 80 && rig.intent().mode() != TeleOpMode.AUTONOMOUS; i++) {
            loop();
        }
        rig.releaseAll().play();
        assertEquals(TeleOpMode.AUTONOMOUS, rig.intent().mode());
        loop();
        loop();
    }

    private void loop() {
        rig.ctx.tS += TeleOpRig.DT;
        rig.ctx.dtS = TeleOpRig.DT;
        rig.ctx.dtCappedS = TeleOpRig.DT;
        rig.ctx.loopIndex++;
        rig.s.requests.clear();
        teleOp.update(rig.in, rig.s, rig.ctx, rig.s.requests);
    }

    private Task task() {
        Task t = teleOp.executor().current();
        assertEquals(TaskKind.SCAN, t.kind);
        return t;
    }

    private double away() {
        return Math.hypot(task().xM - rig.s.xM, task().yM - rig.s.yM);
    }

    @Test
    public void aWebcamDeadFromTheStartNeverDrivesTheRobot() {
        start(Double.POSITIVE_INFINITY);
        for (int i = 0; i < 300; i++) {
            loop();
            assertEquals("loop " + i, 0.0, away(), 0.0);
        }
    }

    @Test
    public void aWebcamLostDuringALookStopsTheRobotAtOnce() {
        start(0.0);
        assertTrue("looking somewhere", away() > 0.5);
        world.frameAgeS = AutonomousTeleOp.PERCEPTION_STALE_S + 0.1;
        loop();
        assertEquals(0.0, away(), 0.0);
    }

    @Test
    public void aLookThatMakesNoHeadwayIsDroppedAndNotTakenAgain() {
        start(0.0);
        double x = task().xM;
        double y = task().yM;
        double t0 = rig.ctx.tS;
        while (task().xM == x && task().yM == y && rig.ctx.tS - t0 < 30.0) {
            loop();
        }
        assertTrue("dropped before the planner's own time box: " + (rig.ctx.tS - t0),
                rig.ctx.tS - t0 < RulePlanner.LOOK_BOX_S - 1.0);
        for (int i = 0; i < 100; i++) {
            loop();
            assertNotEquals("the dropped place", x + " " + y, task().xM + " " + task().yM);
        }
    }

    @Test
    public void scanDrivesThereThenTurnsToFaceThenHolds() {
        BasicTaskExecution exec = new BasicTaskExecution();
        Task t = new Task();
        t.kind = TaskKind.SCAN;
        t.xM = 1.0;
        t.yM = 0.6;
        t.headingRad = -2.0;
        exec.start(t);
        RobotState s = new RobotState();
        s.xM = 2.0;
        s.yM = 2.0;
        LoopContext ctx = new LoopContext();
        Requests req = new Requests();
        DriveGoal goal = new DriveGoal();
        Inputs in = new Inputs();
        exec.tick(in, s, ctx, req, goal);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        assertEquals(1.0, goal.goalXM, 0.0);
        s.xM = 1.0;
        s.yM = 0.6;
        exec.tick(in, s, ctx, req, goal);
        assertEquals("there, not facing it yet", DriveGoal.MODE_POSE, goal.mode);
        assertEquals(-2.0, goal.goalHeadingRad, 0.0);
        s.headingRad = -2.0;
        exec.tick(in, s, ctx, req, goal);
        assertEquals(DriveGoal.MODE_HOLD, goal.mode);
        ctx.tS = 0.6;
        assertEquals(TaskExecution.Status.SUCCEEDED, exec.tick(in, s, ctx, req, goal));
    }
}
