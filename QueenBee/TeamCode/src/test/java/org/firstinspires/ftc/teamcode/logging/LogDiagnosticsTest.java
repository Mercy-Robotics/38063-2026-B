package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Test;

/**
 * The step-14 diagnostics in the log (ARCHITECTURE.md 5.6, 5.7; M1 SEAM handoff): a loop that ran a slow write carries
 * {@code /Loop/SlowWrite} {@code [kind, device, writes]}; a new {@code LoopTimer} overrun record is written once as
 * {@code /Loop/Overrun} {@code [loop, periodMs, slowest, transactions, hard, (kind, device)...]}.
 */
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
        double[] v = doubles(sw.records.get(0).payload);
        assertEquals(SlowWriteQueue.Kind.MOTOR_MODE.ordinal(), v[0], 0);
        assertEquals(5, v[1], 0);
        assertEquals(1, v[2], 0);

        WpilogReader.Entry ov = log.entry(LogSchema.LOOP_OVERRUN);
        assertNotNull(ov);
        assertEquals("the record is written once, on the loop after it was made", 1, ov.records.size());
        double[] o = doubles(ov.records.get(0).payload);
        assertEquals("loop", 2, o[0], 0);
        assertEquals("period ms", 45.0, o[1], 1e-9);
        assertEquals("hard", 1, o[4], 0);
        assertEquals("transactions", 2, o[3], 0);
        assertEquals("5 header values and 2 (kind, device) pairs", 9, o.length);
        assertEquals(TxKind.BULK.ordinal(), o[5], 0);
        assertEquals(TxKind.WRITE.ordinal(), o[7], 0);
        assertEquals(3, o[8], 0);
    }

    private static double[] doubles(byte[] payload) {
        ByteBuffer b = ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN);
        double[] v = new double[payload.length / 8];
        for (int i = 0; i < v.length; i++) {
            v[i] = b.getDouble();
        }
        return v;
    }
}
