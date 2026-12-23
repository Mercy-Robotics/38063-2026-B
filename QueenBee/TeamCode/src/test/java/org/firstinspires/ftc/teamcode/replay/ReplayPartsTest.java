package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.io.replay.ReplayParts;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.logging.LogSchema;

/** The log-backed IOs return the logged inputs bit for bit, record outputs, and run on the logged clock. */
public class ReplayPartsTest {
    static final int LOOPS = 120;

    /** Writes LOOPS busy loops; returns the log and keeps every loop's input and output bytes. */
    static ReplayLog busyLog(byte[][][] inBytes, byte[][][] outBytes) throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        SplittableRandom rng = new SplittableRandom(21);
        LogRecord r = new LogRecord();
        for (int i = 0; i < LOOPS; i++) {
            LogFixtures.context(ctx, i, 777_000_000L);
            LogFixtures.busy(in, out, i, rng);
            in.tuning.count = i % 7 == 0 ? 1 : 0;
            in.tuning.slot[0] = i;
            in.worker.seq = i / 10;
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            m.pump();
            for (int g = 0; g < m.schema.inputGroups(); g++) {
                r.clear();
                in.group(g).write(r);
                inBytes[i][g] = Arrays.copyOf(r.bytes(), r.length());
            }
            for (int g = 0; g < m.schema.outputGroups(); g++) {
                r.clear();
                out.group(g).write(r);
                outBytes[i][g] = Arrays.copyOf(r.bytes(), r.length());
            }
        }
        return ReplayLog.parse(m.finish(), m.schema);
    }

    @Test
    public void everyLoggedLoopFillsEveryInputsClassThroughItsIo() throws Exception {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        byte[][][] inBytes = new byte[LOOPS][s.inputGroups()][];
        byte[][][] outBytes = new byte[LOOPS][s.outputGroups()][];
        ReplayParts parts = new ReplayParts(busyLog(inBytes, outBytes));
        LogRecord r = new LogRecord();
        int loop = 0;
        while (parts.advance()) {
            Inputs in = new Inputs();
            Parts p = parts;
            p.hub().updateInputs(in.hub);
            p.drive().updateInputs(in.drive);
            p.odometry().updateInputs(in.odometry);
            p.imu().updateInputs(in.imu);
            p.turret().updateInputs(in.turret);
            p.shooter().updateInputs(in.shooter);
            p.lift().updateInputs(in.lift);
            p.indexer().updateInputs(in.indexer);
            p.intake().updateInputs(in.intake);
            p.shovel().updateInputs(in.shovel);
            p.walls().updateInputs(in.walls);
            p.limelight().updateInputs(in.limelight);
            p.webcam().updateInputs(in.webcam);
            p.led().updateInputs(in.led);
            p.gamepads().updateInputs(in.gamepad);
            p.match().updateInputs(in.match);
            assertTrue("Robot takes timing, tuning, and worker from the log", p.replaysExtras());
            p.readExtras(in.timing, in.tuning, in.worker);
            for (int g = 0; g < s.inputGroups(); g++) {
                r.clear();
                in.group(g).write(r);
                assertArrayEquals("loop " + loop + " " + s.inputGroupName(g), inBytes[loop][g],
                        Arrays.copyOf(r.bytes(), r.length()));
            }
            assertEquals("the replay clock is the logged clock", 777_000_000L + loop * LogFixtures.LOOP_NS,
                    parts.clock().nowNs());
            loop++;
        }
        assertEquals(LOOPS, loop);
    }

    @Test
    public void outputsAreRecordedNotSentAndMatchTheLog() throws Exception {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        byte[][][] inBytes = new byte[LOOPS][s.inputGroups()][];
        byte[][][] outBytes = new byte[LOOPS][s.outputGroups()][];
        ReplayLog log = busyLog(inBytes, outBytes);
        ReplayParts parts = new ReplayParts(log);
        assertTrue(parts.advance());
        int g = s.outputGroupIndex("Turret");
        assertArrayEquals(outBytes[0][g], log.output(0, g));
        Outputs logged = new Outputs();
        LogRecord r = new LogRecord();
        r.load(outBytes[0][g], 0, outBytes[0][g].length);
        logged.turret.read(r);
        assertNull("nothing recorded before the IO is called", parts.replayedOutput(g));
        parts.turret().applyOutputs(logged.turret);
        LogRecord rec = parts.replayedOutput(g);
        assertNotNull(rec);
        assertArrayEquals(outBytes[0][g], Arrays.copyOf(rec.bytes(), rec.length()));
        assertTrue(parts.advance());
        assertNull("recorded outputs are per loop", parts.replayedOutput(g));
    }
}
