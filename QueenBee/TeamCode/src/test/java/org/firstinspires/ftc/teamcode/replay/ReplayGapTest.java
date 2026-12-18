package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.io.replay.ReplayParts;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 and 5.2 {@code ReplayGapTest}: a log with a dropped loop stops at the first missing loop index and says
 * "replay not valid after loop N", never a false mismatch; a cut-off file stops before its last loop.
 */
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
        // A ring that holds the header plus the first key frame, and about 6 busy loops (6,500 B since the M1 header
        // gained /Loop/SlowWrite and /Loop/Overrun; at 6,000 the first frame no longer fit beside the header; 7,200 B
        // since the header gained the viewer entries, docs/SIM-VIEW.md 6; 8,000 B since the webcam records gained the
        // AUTONOMY.md 5.3 fields).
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
