package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/** A slow write and a new overrun record are each logged once, on their loop. */
public class LogDiagnosticsTest {
    @Test
    public void slowWritesAndOverrunRecordsAreLoggedOnce() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        long[] now = {0};
        LoopTimer timer = new LoopTimer(() -> now[0]);
        TxCounter tx = new TxCounter();
        SlowWriteQueue slow = new SlowWriteQueue(tx, (kind, device, arg, value) -> { });
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        for (int i = 0; i < 4; i++) {
            LogFixtures.context(ctx, i, 1_000_000_000L);
            now[0] += i == 2 ? 45_000_000L : 20_000_000L;      // the period closing at loop 2 is a hard overrun
            timer.beginLoop();
            tx.beginLoop();
            slow.beginLoop();
            tx.add(TxKind.BULK, 0);
            tx.add(TxKind.WRITE, 3);
            if (i == 1) {
                slow.offer(SlowWriteQueue.Kind.MOTOR_MODE, 5, 1, 0.0);
                slow.runOne();
            }
            m.log.recordInputs(ctx, in);
            m.log.recordDiagnostics(timer, slow);
            m.log.recordOutputs(ctx, out);
            timer.begin(LoopSection.WRITE);
            timer.end(LoopSection.WRITE);
            timer.endLoop(i, tx);
            m.pump();
        }
        WpilogReader.Log log = WpilogReader.read(m.finish());
        WpilogReader.Entry sw = log.entry(LogSchema.LOOP_SLOW_WRITE);
        assertNotNull(sw);
        assertEquals("one loop ran a slow write", 1, sw.records.size());
        double[] v = sw.records.get(0).asDoubles();
        assertEquals(SlowWriteQueue.Kind.MOTOR_MODE.ordinal(), v[0], 0);
        assertEquals(5, v[1], 0);
        assertEquals(1, v[2], 0);

        WpilogReader.Entry ov = log.entry(LogSchema.LOOP_OVERRUN);
        assertNotNull(ov);
        assertEquals("the record is written once, on the loop after it was made", 1, ov.records.size());
        double[] o = ov.records.get(0).asDoubles();
        assertEquals("loop", 2, o[0], 0);
        assertEquals("period ms", 45.0, o[1], 1e-9);
        assertEquals("hard", 1, o[4], 0);
        assertEquals("transactions", 2, o[3], 0);
        assertEquals("5 header values and 2 (kind, device) pairs", 9, o.length);
        assertEquals(TxKind.BULK.ordinal(), o[5], 0);
        assertEquals(TxKind.WRITE.ordinal(), o[7], 0);
        assertEquals(3, o[8], 0);
    }
}
