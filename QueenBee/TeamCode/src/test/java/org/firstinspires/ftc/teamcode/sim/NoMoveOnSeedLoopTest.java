package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.junit.Test;

/**
 * The AUTO-SPIN start rule in the full loop (AUTO-SPIN.md 6.1 and 8, M1-PLAN.md 5.2): with a path requested from the
 * very first loop, {@code PedroBridge} starts nothing while the Pinpoint is CALIBRATING after power-up (0.25 s), nothing
 * on the loop the start pose is seeded into the {@code OdometryOnlyPose} offset, and starts on the next loop; the robot
 * does not move before that. A recalibration mid-run (status not READY) holds the next start the same way. The
 * Pinpoint is never written (Pedro's pose and reset requests stay at 0).
 */
public class NoMoveOnSeedLoopTest {
    @Test
    public void noPathStartsBeforeReadyOrOnTheSeedLoop() {
        SimKineticPort k = new SimKineticPort();
        SimWorld.Options o = new SimWorld.Options().seed(21).start(1.0, 1.0, 0.0);
        Scenarios.PedroRun run = Scenarios.pedro(o, SimTiming.Mode.IDEAL, k);
        MatchRunner r = run.runner;
        PedroBridge b = run.bridge;
        r.phase(MatchInputs.Phase.RUNNING);                    // a worst case: START before the Pinpoint is READY
        b.follow(PedroRig.line(1.0, 1.0, 0.0, 2.0, 1.0, 0.0), 2.0, 1.0, 0.0, 5.0);

        int notReadyLoops = 0;
        long seededLoop = -1;
        long startedLoop = -1;
        for (int i = 0; i < 60 && startedLoop < 0; i++) {
            r.loop();
            RobotState s = r.robot.state();
            OdometryInputs odo = r.robot.inputs().odometry;
            if (odo.status != OdometryInputs.Status.READY) {
                notReadyLoops++;
                assertEquals("refused while not READY", PedroBridge.Refusal.NOT_READY, b.refusal());
            }
            if (s.poseSeededThisLoop) {
                seededLoop = r.robot.loopContext().loopIndex;
                assertEquals("refused on the seed loop", PedroBridge.Refusal.SEED_LOOP, b.refusal());
                assertEquals("no path on the seed loop", 0, b.pathsStarted());
            }
            if (b.pathsStarted() == 1) {
                startedLoop = r.robot.loopContext().loopIndex;
            } else {
                assertTrue("zero drive power before the start", r.robot.outputs().drive.isZero());
                assertEquals("the robot has not moved", 1.0, r.world.chassis.xM, 1e-9);
                assertEquals(0.0, r.world.chassis.headingRad, 1e-9);
            }
        }
        assertTrue("the power-up calibration held the start (" + notReadyLoops + " loops)", notReadyLoops >= 10);
        assertTrue("seeded", seededLoop >= 0);
        assertEquals("the path starts the loop after the seed", seededLoop + 1, startedLoop);
        assertEquals("the Pinpoint is never written by Pedro", 0, b.localizerRequests());
    }

    @Test
    public void aRecalibrationHoldsTheNextStart() {
        SimKineticPort k = new SimKineticPort();
        Scenarios.PedroRun run = Scenarios.pedro(new SimWorld.Options().seed(22).start(1.0, 1.0, 0.0),
                SimTiming.Mode.IDEAL, k);
        MatchRunner r = run.runner;
        PedroBridge b = run.bridge;
        r.loops(25);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(3);
        r.world.pinpoint.requestRecalibrate();
        b.follow(PedroRig.line(1.0, 1.0, 0.0, 2.0, 1.0, 0.0), 2.0, 1.0, 0.0, 5.0);
        int held = 0;
        for (int i = 0; i < 40 && b.pathsStarted() == 0; i++) {
            r.loop();
            if (b.pathsStarted() == 0) {
                held++;
                assertEquals(PedroBridge.Refusal.NOT_READY, b.refusal());
            }
        }
        assertEquals(1, b.pathsStarted());
        assertTrue("held through the 0.25 s calibration (" + held + " loops)", held >= 10);
    }
}
