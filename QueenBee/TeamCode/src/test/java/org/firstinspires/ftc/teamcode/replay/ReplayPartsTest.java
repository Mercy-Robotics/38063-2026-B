package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.replay.LogBackedIO;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.io.replay.ReplayParts;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.5 {@code ReplayPartsTest} (M1-PLAN.md 6.1): a logged loop fills every Inputs class through the
 * log-backed IOs, bit for bit; outputs are recorded, not sent; the replay clock returns the logged clock reading.
 */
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
                m.schema.writeInput(g, in, r);
                inBytes[i][g] = Arrays.copyOf(r.bytes(), r.length());
            }
            for (int g = 0; g < m.schema.outputGroups(); g++) {
                r.clear();
                m.schema.writeOutput(g, out, r);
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
            p.hub().beginLoop(parts.loopIndex(), parts.loggedContext().tS);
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
                s.writeInput(g, in, r);
                assertArrayEquals("loop " + loop + " " + s.inputGroupName(g), inBytes[loop][g],
                        Arrays.copyOf(r.bytes(), r.length()));
            }
            assertEquals("the replay clock is the logged clock", 777_000_000L + loop * LogFixtures.LOOP_NS,
                    parts.clock().nowNs());
            loop++;
        }
        assertEquals(LOOPS, loop);
        assertEquals("", parts.validity());
    }

    @Test
    public void outputsAreRecordedNotSentAndMatchTheLog() throws Exception {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        byte[][][] inBytes = new byte[LOOPS][s.inputGroups()][];
        byte[][][] outBytes = new byte[LOOPS][s.outputGroups()][];
        ReplayParts parts = new ReplayParts(busyLog(inBytes, outBytes));
        assertTrue(parts.advance());
        Outputs logged = new Outputs();
        parts.fillLoggedOutputs(logged);
        int g = s.outputGroupIndex("Turret");
        assertNull("nothing recorded before the IO is called", parts.replayedOutput(g));
        parts.turret().applyOutputs(logged.turret);
        LogRecord rec = parts.replayedOutput(g);
        assertNotNull(rec);
        assertArrayEquals(outBytes[0][g], Arrays.copyOf(rec.bytes(), rec.length()));
        assertArrayEquals(outBytes[0][g], parts.loggedOutput(g));
        // Every IO with outputs records them; none has a device to send to.
        parts.drive().applyOutputs(logged.drive);
        parts.shovel().applyOutputs(logged.shovel);
        for (LogBackedIO io : parts.all()) {
            if (io.outputGroup() >= 0 && (io.outputGroup() == g || io.outputGroup() == s.outputGroupIndex("Drive")
                    || io.outputGroup() == s.outputGroupIndex("Shovel"))) {
                assertEquals(1, io.outputsRecorded());
            }
        }
        assertTrue(parts.advance());
        assertNull("recorded outputs are per loop", parts.replayedOutput(g));
    }

    @Test
    public void everyIoIsNamedForItsInterface() {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        ReplayParts parts = new ReplayParts(emptyLog(s));
        for (LogBackedIO io : parts.all()) {
            String name = io.getClass().getSimpleName();
            assertTrue(name, name.endsWith("IOReplay"));
            boolean implementsIo = false;
            for (Class<?> c : io.getClass().getInterfaces()) {
                implementsIo |= (c.getSimpleName() + "Replay").equals(name);
            }
            assertTrue(name + " implements " + name.replace("Replay", ""), implementsIo);
        }
        assertEquals(16, parts.all().length);
        assertFalse(parts.advance());
    }

    static ReplayLog emptyLog(LogSchema s) {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        try {
            return ReplayLog.parse(m.finish(), s);
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }
}
