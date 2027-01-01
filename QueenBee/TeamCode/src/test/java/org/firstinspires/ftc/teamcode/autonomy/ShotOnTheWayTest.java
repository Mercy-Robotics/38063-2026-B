package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/** With balls aboard and a good shot from the moving robot, a drive fires on its way, slowly enough for the gate. */
public class ShotOnTheWayTest {
    private final BasicTaskExecution exec = new BasicTaskExecution();
    private final RobotState s = new RobotState();
    private final DriveGoal goal = new DriveGoal();

    private Requests drive(TaskKind kind, boolean shot) {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = shot;
        s.shot.pMake = shot ? 0.9 : 0.0;
        s.xM = 3.0;
        s.yM = 0.5;
        Task t = new Task();
        t.clear();
        t.kind = kind;
        t.xM = 0.8;
        t.yM = 0.5;
        exec.start(t);
        LoopContext ctx = new LoopContext();
        Requests req = new Requests();
        Inputs in = new Inputs();
        in.limelight.connected = true;
        exec.tick(in, s, ctx, req, goal);
        return req;
    }

    @Test
    public void onTheWayToAPickupOrTheParkItFiresAndSlows() {
        for (TaskKind k : new TaskKind[] {TaskKind.COLLECT_SEEN, TaskKind.PARK}) {
            assertTrue(k.name(), drive(k, true).fireAsked);
            assertTrue(k.name(), goal.speedCap <= ShotOnTheWay.CAP);
            assertFalse(k.name(), drive(k, false).fireAsked);
            assertEquals(k.name(), BasicTaskExecution.DRIVE_CAP, goal.speedCap, 1e-9);
        }
    }

    @Test
    public void aShotDriveSlowsForAGoodShotAnywhereOnTheWay() {
        s.fire.block(org.firstinspires.ftc.teamcode.shot.FireReason.NO_RECENT_FIX); // so shootHere does not stop it
        drive(TaskKind.SHOOT, true);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        assertEquals(ShotOnTheWay.CAP, goal.speedCap, 1e-9);
    }

    @Test
    public void atTheFirstGoodShotItRollsTowardTheNextPickupAndStandsWhereTheShotGoes() {
        s.sup.countKnown = true;
        s.sup.heldCount = 2;
        s.shot.feasible = true;
        s.shot.pMake = 0.9;
        s.xM = 2.0;
        s.yM = 0.5;
        Task t = new Task();
        t.clear();
        t.kind = TaskKind.SHOOT;
        t.xM = 0.8;
        t.yM = 0.5;
        t.nextXM = 3.0;
        t.nextYM = 0.6;
        exec.start(t);
        Inputs in = new Inputs();
        in.limelight.connected = true;
        LoopContext ctx = new LoopContext();
        exec.tick(in, s, ctx, new Requests(), goal);
        assertEquals(DriveGoal.MODE_PATH, goal.mode);
        assertEquals(3.0, goal.goalXM, 1e-9);
        assertEquals(ShotOnTheWay.CAP, goal.speedCap, 1e-9);
        s.shot.feasible = false;
        s.xM = 2.3;
        ctx.tS = 0.1;
        exec.tick(in, s, ctx, new Requests(), goal);
        ctx.tS = 1.0;
        exec.tick(in, s, ctx, new Requests(), goal);
        assertEquals(DriveGoal.MODE_POSE, goal.mode);
        assertEquals(2.3, goal.goalXM, 1e-9);
    }
}
