package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** The AUTO on the whole robot loop in the sim, with no world model unless a test gives one. */
public class AutoRobotLoopTest {
    @Test
    public void onlyTheCrewsHoldConfirmsTheZeroAndTheCount() {
        AutoRig a = new AutoRig(3, new TuningShadow(), WorldStep.NONE);
        a.r.loops(200);
        assertFalse(a.r.robot.state().sup.turretZeroValid);
        assertFalse(a.r.robot.state().sup.countKnown);
        a.start(200);
        assertTrue(a.r.robot.state().sup.turretZeroValid);
        assertEquals(4, a.r.robot.state().sup.heldCount);
    }

    @Test
    public void mode1RunsTasksAndStopsAtTheEndOfAuto() {
        AutoRig a = new AutoRig(3, new TuningShadow(), WorldStep.NONE);
        AutoRequestSource src = a.src;
        MatchRunner r = a.r;
        a.start(100);
        assertEquals(AutoDirector.MODE_PLANNER, src.director().mode());
        r.loop();
        assertTrue("the INIT plan was ready at START", src.director().plansReceived >= 1);
        assertTrue("the first task started at START", src.tasksStarted() >= 1);
        RobotState s = r.robot.state();
        double maxMove = 0.0;
        while (a.before(31.0)) {
            r.loop();
            maxMove = Math.max(maxMove, a.movedM());
        }
        System.out.println("AUTO loop: tasks " + src.tasksStarted() + ", plans " + src.director().plansUsed
                + ", fallbacks " + src.director().fallbacksUsed + ", moved " + maxMove + " m, end ("
                + s.xM + ", " + s.yM + ")");
        assertTrue("tasks ran: " + src.tasksStarted(), src.tasksStarted() >= 2);
        assertTrue("the robot left its start: " + maxMove, maxMove > 0.3);
        assertTrue("every wheel is stopped after the AUTO", r.robot.outputs().drive.isZero());
    }

    /** A world with one fixed robot track. */
    static final class ParkedTrack implements WorldStep {
        final WorldTable table = new WorldTable();

        ParkedTrack(double x, double y, double radius, TrackKind kind) {
            table.robotCount = 1;
            table.robotX[0] = x;
            table.robotY[0] = y;
            table.robotRadius[0] = radius;
            table.robotKind[0] = kind;
            table.robotConf[0] = 1.0;
            table.robotStationaryS[0] = 10.0;
        }

        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx) {
        }

        @Override
        public WorldView view() {
            return table;
        }
    }

    /** The partner is a track only (no body in the sim), so only the avoider keeps the robot off it. */
    @Test
    public void aPartnerParkedInThePlannedLaneStopsTheRobotShort() {
        double[] lane = AutoRig.lanePoint(3, 1.0);
        assertTrue("the plan drives 1 m off its start", lane != null);
        double radius = 0.3;
        AutoRig a = new AutoRig(3, new TuningShadow(), new ParkedTrack(lane[0], lane[1], radius, TrackKind.PARTNER));
        AutoRequestSource src = a.src;
        AutoDriveStep drive = (AutoDriveStep) a.hooks.drive;
        MatchRunner r = a.r;
        a.start(100);
        RobotState s = r.robot.state();
        double minEdge = Double.POSITIVE_INFINITY;
        int yields = 0;
        while (a.before(30.0)) {
            r.loop();
            // The true pose, with our half diagonal all around: conservative.
            double d = Math.hypot(r.world.chassis.xM - lane[0], r.world.chassis.yM - lane[1]);
            minEdge = Math.min(minEdge, d - radius - StaticKeepOuts.HALF_DIAGONAL_M);
            int why = drive.avoid().reason;
            if (why == AvoidResult.YIELD || why == AvoidResult.SLOW_NEAR_ROBOT
                    || why == AvoidResult.STOP_TIME_TO_CONTACT) {
                yields++;
            }
        }
        System.out.println("AUTO partner in the lane at (" + lane[0] + ", " + lane[1] + "): closest edge " + minEdge
                + " m (corner reach), " + yields + " loops slowed or stopped, tasks " + src.tasksStarted()
                + ", end (" + s.xM + ", " + s.yM + ")");
        assertTrue("the avoider acted on the partner track", yields > 0);
        assertTrue("no contact with the partner: closest edge " + minEdge, minEdge > 0.0);
    }

    @Test
    public void mode2ScriptIsSelectable() {
        AutoRig a = new AutoRig(4, new TuningShadow(), WorldStep.NONE);
        AutoRequestSource src = a.src;
        assertTrue("Mode 1 and every script", src.choices() >= 2);
        src.setChoice(1);
        a.start(20);
        assertEquals(AutoDirector.MODE_SCRIPT, src.director().mode());
        a.r.loops(300);
        assertTrue("the script started its first task", src.tasksStarted() >= 1);
        assertEquals(0, src.director().plansReceived);
    }

    /** Covers the request source and the drive step; the rest of the loop is only printed. */
    @Test
    public void theAutoStepsAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        SimKineticPort kinetic = new SimKineticPort();
        kinetic.competitionMode(true);
        long[] acc = new long[2];
        AutoRig a = new AutoRig(5, kinetic, new TuningShadow(), WorldStep.NONE, h -> {
            RequestSource rq = h.requests;
            DriveStep dr = h.drive;
            return h.withRequests((in, s, ctx, out) -> acc[0] += meter.measure(() -> rq.update(in, s, ctx, out)))
                    .withDrive((in, s, ctx, out) -> acc[1] += meter.measure(() -> dr.step(in, s, ctx, out)));
        });
        AutoRequestSource src = a.src;
        MatchRunner r = a.r;
        a.start(100);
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
        System.out.println("ZERO-ALLOC auto per 200 loops:" + rep + ", t " + src.matchTimeS() + " s, plans "
                + src.director().plansReceived);
        assertTrue("the planner ran", src.director().plansReceived >= 2);
        assertEquals("bytes in the AUTO loop:" + rep, 0, best);
    }
}
