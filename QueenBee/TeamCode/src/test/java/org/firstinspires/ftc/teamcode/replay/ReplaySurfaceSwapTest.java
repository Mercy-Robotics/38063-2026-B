package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayOutputStream;
import java.util.concurrent.atomic.AtomicReference;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.ByteRing;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

/**
 * SHOT-PHYSICS.md 13 and M4-PLAN.md 7 step 4: a practice rebuild in INIT swaps a new surface through the logged
 * {@code WorkerInputs}, and replay of that log rebuilds the same surface from the logged tuning and swaps it on the same
 * loop, bit for bit (no "surface not bit-identical"). A POLLEN eta0 change through the tuning channel at INIT loop 5 is
 * the trigger; the sim's inline worker runs one row per INIT loop.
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
        LogSchema schema = LogSchema.standard(LogMetadata.World.SIM);
        LogMetadata meta = LogMetadata.builder().buildHash("test").world(LogMetadata.World.SIM).mode("surface-swap")
                .timing("IDEAL").seed(31L).build();
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        ByteRing ring = new ByteRing(schema.ringBytes());
        LogWriterThread writer = new LogWriterThread(ring, new LogWriterThread.Sink() {
            @Override
            public void write(byte[] b, int off, int n) {
                file.write(b, off, n);
            }

            @Override
            public void sync() {
            }

            @Override
            public void close() {
            }
        }, null, () -> 0L, LogWriterThread.DEFAULT_SYNC_PERIOD_S);
        InputLog log = new InputLog(schema, meta, ring, writer, null);
        log.open();
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(31L), SimTiming.Mode.IDEAL, new SimKineticPort(),
                new RobotHooks().withRecorder(log));
        log.attachAlerts(r.robot.alerts());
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
            writer.pump();
            swapped |= rb.swappedSlot() == ShotSurfaceRebuild.SLOT_POLLEN;
        }
        assertTrue("the practice rebuild finished and swapped in INIT", swapped);
        assertFalse(rb.rebuilding());
        swappedSpinRatio = rb.surface(ShotSurfaceRebuild.SLOT_POLLEN).spinRatio();
        assertNotEquals(spin0, swappedSpinRatio, 0.0);
        r.phase(MatchInputs.Phase.RUNNING);
        for (int i = 0; i < 20; i++) {
            r.loop();
            writer.pump();
        }
        r.robot.stop();
        log.stop();
        writer.pump();
        return file.toByteArray();
    }
}
