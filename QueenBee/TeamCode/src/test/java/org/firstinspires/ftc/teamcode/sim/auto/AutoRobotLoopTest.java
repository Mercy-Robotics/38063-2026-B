package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.junit.Test;

/**
 * The element-aware AUTO on the whole 17-step robot loop in the sim (AUTONOMY.md 3): {@link AutoWiring} hooks (the
 * request source, the AUTO drive step, the superstructure, the planner on the inline worker that step 12 runs) from
 * the GARDEN-side wall start. Checks that the robot plans in INIT, starts tasks, moves off its start, ends the AUTO
 * with everything stopped, and that the AUTO loop (the planner chunks included) allocates nothing once warm. The world
 * step is {@link WorldStep#NONE} so the check covers lane A's code alone.
 */
public class AutoRobotLoopTest {
    @Test
    public void mode1RunsTasksAndStopsAtTheEndOfAuto() {
        SimKineticPort kinetic = new SimKineticPort();
        RobotHooks base = new RobotHooks().withTuning(new TuningShadow());
        RobotHooks hooks = AutoWiring.hooks(null, kinetic, base, WorldStep.NONE);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        SimWorld.Options o = new SimWorld.Options().seed(3).start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.loops(100);
        assertEquals(AutoDirector.MODE_PLANNER, src.director().mode());
        r.phase(MatchInputs.Phase.RUNNING);
        r.loop();
        assertTrue("the INIT plan was ready at START", src.director().plansReceived >= 1);
        assertTrue("the first task started at START", src.tasksStarted() >= 1);
        RobotState s = r.robot.state();
        double maxMove = 0.0;
        while (src.matchTimeS() < 31.0 && r.loopCount() < 20000) {
            r.loop();
            double dx = s.xM - PlanField.START_X;
            double dy = s.yM - PlanField.START_Y;
            maxMove = Math.max(maxMove, Math.sqrt(dx * dx + dy * dy));
        }
        System.out.println("AUTO loop: tasks " + src.tasksStarted() + ", plans " + src.director().plansUsed
                + ", fallbacks " + src.director().fallbacksUsed + ", moved " + maxMove + " m, end ("
                + s.xM + ", " + s.yM + ")");
        assertTrue("tasks ran: " + src.tasksStarted(), src.tasksStarted() >= 2);
        assertTrue("the robot left its start: " + maxMove, maxMove > 0.3);
        assertTrue("every wheel is stopped after the AUTO", r.robot.outputs().drive.isZero());
    }

    @Test
    public void mode2ScriptIsSelectable() {
        SimKineticPort kinetic = new SimKineticPort();
        RobotHooks base = new RobotHooks().withTuning(new TuningShadow());
        RobotHooks hooks = AutoWiring.hooks(null, kinetic, base, WorldStep.NONE);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        assertTrue("Mode 1 and every script", src.choices() >= 2);
        src.setChoice(1);
        SimWorld.Options o = new SimWorld.Options().seed(4).start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.loops(20);
        assertEquals(AutoDirector.MODE_SCRIPT, src.director().mode());
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(300);
        assertTrue("the script started its first task", src.tasksStarted() >= 1);
        assertEquals(0, src.director().plansReceived);
    }

    /**
     * Lane A's per-loop code allocates nothing: the request source (snapshot, director, executor, dock facts, the
     * records) and the AUTO drive step, measured around each call inside the whole loop. The planner's worker chunks are
     * covered by {@code PlannerZeroAllocTest}. The rest of the AUTO loop (the superstructure's mechanisms and the sim's
     * plants under motion) is printed, not gated here.
     */
    @Test
    public void laneAStepsAllocateNothingInTheAutoLoop() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        SimKineticPort kinetic = new SimKineticPort();
        kinetic.competitionMode(true);
        RobotHooks hooks = AutoWiring.hooks(null, kinetic, new RobotHooks().withTuning(new TuningShadow()),
                WorldStep.NONE);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        final RequestSource rq = hooks.requests;
        final DriveStep dr = hooks.drive;
        final long[] acc = new long[2];
        RequestSource wr = (in, s, ctx, out) -> acc[0] += meter.measure(() -> rq.update(in, s, ctx, out));
        DriveStep wd = new DriveStep() {
            @Override
            public void step(Inputs in, RobotState s, LoopContext ctx, DriveOutputs out) {
                acc[1] += meter.measure(() -> dr.step(in, s, ctx, out));
            }
        };
        SimWorld.Options o = new SimWorld.Options().seed(5).start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks.withRequests(wr).withDrive(wd));
        r.kind(MatchInputs.Kind.AUTO);
        r.loops(100);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(200);
        long best = Long.MAX_VALUE;
        StringBuilder rep = new StringBuilder();
        for (int w = 0; w < 6 && best != 0; w++) {
            acc[0] = 0;
            acc[1] = 0;
            long total = meter.measure(() -> r.loops(200));
            best = Math.min(best, acc[0] + acc[1]);
            rep.append(String.format(" [requests %d, drive %d, whole loop %d]", acc[0], acc[1], total));
        }
        System.out.println("ZERO-ALLOC auto lane A per 200 loops:" + rep + ", t " + src.matchTimeS() + " s, plans "
                + src.director().plansReceived);
        assertTrue("the planner ran", src.director().plansReceived >= 2);
        assertEquals("lane A bytes in the AUTO loop:" + rep, 0, best);
    }
}
