package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.io.replay.ReplayParts;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;

/** A log with a dropped loop, or cut off, replays only up to the last loop it can prove, never as a false mismatch. */
public class ReplayGapTest {
    /** Logs 60 loops, holding the writer (an SD stall) so loops 30 to some N are dropped. */
    static byte[] logWithDrop(LogFixtures.MemoryLog m) {
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        SplittableRandom rng = new SplittableRandom(8);
        for (int i = 0; i < 60; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            if (i < 30 || i >= 45) {
                m.pump();
            }
        }
        return m.finish();
    }

    @Test
    public void replayStopsAtTheFirstMissingLoopIndex() throws Exception {
        // A ring that holds the header, the first key frame, and a few busy loops.
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 8_000);
        byte[] file = logWithDrop(m);
        assertTrue("loops were dropped", m.log.framesDropped() > 0);
        ReplayLog log = ReplayLog.parse(file, m.schema);
        int valid = log.validLoops();
        long lastGood = log.loopIndex(valid - 1);
        assertTrue("the gap starts after loop 30", lastGood >= 30 && lastGood < 45);
        assertEquals(log.loopIndex(valid - 1) + 1 + m.log.framesDropped(), log.loopIndex(valid));
        assertEquals("replay not valid after loop " + lastGood, log.validity());
        ReplayParts parts = new ReplayParts(log);
        int n = 0;
        while (parts.advance()) {
            assertEquals(n, parts.loopIndex());
            n++;
        }
        assertEquals("replay compares only the loops before the gap", valid, n);
        assertEquals(lastGood + 1, n);
        assertFalse("and stays stopped", parts.advance());
    }

    @Test
    public void aCutOffFileStopsBeforeItsLastLoop() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        byte[] whole = logWithDrop(m);
        ReplayLog full = ReplayLog.parse(whole, m.schema);
        assertEquals("", full.validity());
        assertEquals(60, full.validLoops());
        // A power cut: the end record and part of the last loop are missing.
        byte[] cut = Arrays.copyOf(whole, whole.length - 40);
        ReplayLog log = ReplayLog.parse(cut, m.schema);
        assertEquals(59, log.validLoops());
        assertEquals("replay not valid after loop 58 (file cut off)", log.validity());
    }
}
