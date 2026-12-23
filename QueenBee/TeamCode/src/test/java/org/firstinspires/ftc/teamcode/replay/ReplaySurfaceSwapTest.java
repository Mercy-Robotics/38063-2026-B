package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.concurrent.atomic.AtomicReference;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * A practice rebuild in INIT swaps a new shot surface through the logged {@code WorkerInputs}; replay rebuilds the same
 * surface from the logged tuning and swaps it on the same loop.
 */
public class ReplaySurfaceSwapTest {
    private static final int TUNE_LOOP = 5;
    private static final int INIT_MAX = 400;
    private static double swappedSpinRatio;

    @Test
    public void aPracticeRebuildReplaysBitForBit() throws Exception {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            double etaStart = QbTuning.Shot.ETA0_POLLEN;
            byte[] wpilog = record();
            QbTuning.Shot.ETA0_POLLEN = etaStart; // replay starts from the startup tuning; the log carries the change
            TuningShadow.bump();
            AtomicReference<Robot> replayed = new AtomicReference<>();
            ReplayHarness.Result res = ReplayHarness.replay(wpilog, LogMetadata.World.SIM, new RobotHooks(),
                    replayed::set, ReplayHarness.NONE);
            assertTrue(res.difference, res.matched());
            ShotSurfaceRebuild rb = replayed.get().shotStep().rebuild();
            assertEquals("the replay rebuilt the swapped surface once", 1, replayed.get().shotStep().replayBuilds());
            assertEquals(0, rb.swapMisses());
            assertEquals(swappedSpinRatio, rb.surface(ShotSurfaceRebuild.SLOT_POLLEN).spinRatio(), 0.0);
        } finally {
            saved.restore();
        }
    }

    private static byte[] record() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.SIM, 0);
        InputLog log = m.log;
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(31L), SimTiming.Mode.IDEAL, new SimKineticPort(),
                new RobotHooks().withRecorder(log));
        r.kind(MatchInputs.Kind.TELEOP);
        r.phase(MatchInputs.Phase.INIT);
        ShotSurfaceRebuild rb = r.robot.shotStep().rebuild();
        double spin0 = rb.surface(ShotSurfaceRebuild.SLOT_POLLEN).spinRatio();
        boolean swapped = false;
        for (int i = 0; i < INIT_MAX && !(swapped && !rb.rebuilding()); i++) {
            if (i == TUNE_LOOP) {
                QbTuning.Shot.ETA0_POLLEN += 0.15;
                TuningShadow.bump();
            }
            r.loop();
            m.pump();
            swapped |= rb.swappedSlot() == ShotSurfaceRebuild.SLOT_POLLEN;
        }
        assertTrue("the practice rebuild finished and swapped in INIT", swapped);
        assertFalse(rb.rebuilding());
        swappedSpinRatio = rb.surface(ShotSurfaceRebuild.SLOT_POLLEN).spinRatio();
        assertNotEquals(spin0, swappedSpinRatio, 0.0);
        r.phase(MatchInputs.Phase.RUNNING);
        for (int i = 0; i < 20; i++) {
            r.loop();
            m.pump();
        }
        r.robot.stop();
        return m.finish();
    }
}
