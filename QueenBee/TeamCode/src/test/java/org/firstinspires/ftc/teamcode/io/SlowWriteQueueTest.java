package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.junit.Test;

/** TEST-PLAN.md 4.4: at most one slow write per loop; logged; a stop never waits in the queue. */
public class SlowWriteQueueTest {
    private final TxCounter tx = new TxCounter();
    private final List<String> done = new ArrayList<>();
    private final SlowWriteQueue q = new SlowWriteQueue(tx, new SlowWriteQueue.Executor() {
        @Override
        public void execute(SlowWriteQueue.Kind kind, int device, int arg, double value) {
            done.add(kind + "/" + device + "/" + arg);
        }
    });

    @Test
    public void atMostOnePerLoopInOrder() {
        q.offer(SlowWriteQueue.Kind.MOTOR_MODE, 0, 1, 0);
        q.offer(SlowWriteQueue.Kind.PIDF, 1, 0, 2.5);
        q.offer(SlowWriteQueue.Kind.CURRENT_ALERT, 2, 0, 6.0);
        for (int loop = 0; loop < 5; loop++) {
            tx.beginLoop();
            q.beginLoop();
            q.runOne();
            assertFalse("a second write in the same loop is refused", q.runOne());
            assertTrue(tx.txOf(TxKind.SLOW_WRITE) <= 1);
        }
        assertEquals(3, done.size());
        assertEquals("MOTOR_MODE/0/1", done.get(0));
        assertEquals("CURRENT_ALERT/2/0", done.get(2));
        assertEquals(SlowWriteQueue.Kind.CURRENT_ALERT, q.lastKind());
        assertEquals(2, q.lastDevice());
        assertEquals(3, q.written());
        assertEquals(3, tx.txCumulative(TxKind.SLOW_WRITE));
    }

    @Test
    public void aRepeatedOfferReplacesTheWaitingOne() {
        q.offer(SlowWriteQueue.Kind.DIRECTION, 3, 0, 0);
        q.offer(SlowWriteQueue.Kind.DIRECTION, 3, 1, 0);
        assertEquals(1, q.pending());
        q.beginLoop();
        q.runOne();
        assertEquals("DIRECTION/3/1", done.get(0));
    }

    @Test
    public void aFullQueueDropsAndCounts() {
        for (int i = 0; i < SlowWriteQueue.CAPACITY; i++) {
            assertTrue(q.offer(SlowWriteQueue.Kind.MOTOR_MODE, i, 0, 0));
        }
        assertFalse(q.offer(SlowWriteQueue.Kind.MOTOR_MODE, 999, 0, 0));
        assertEquals(1, q.dropped());
    }

    @Test
    public void aStopNeverWaitsInTheQueue() {
        for (SlowWriteQueue.Kind k : SlowWriteQueue.Kind.values()) {
            String n = k.name();
            assertFalse(n + ": no power, position, or stop kind may exist",
                    n.contains("POWER") || n.contains("POSITION") || n.contains("STOP"));
        }
        OutputCache cache = new OutputCache(tx, 2);
        int m = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 0);
        for (int i = 0; i < 10; i++) {
            q.offer(SlowWriteQueue.Kind.PIDF, i, 0, 0);
        }
        tx.beginLoop();
        cache.beginLoop(1);
        q.beginLoop();
        assertTrue(cache.shouldSend(m, 0.6));
        assertTrue("the stop goes out the same loop with 10 slow writes waiting", cache.shouldSend(m, 0.0));
        q.runOne();
        assertEquals(2, tx.txOf(TxKind.WRITE));
        assertEquals(1, tx.txOf(TxKind.SLOW_WRITE));
    }

    @Test
    public void aThrowingExecutorIsCountedNotPropagated() {
        SlowWriteQueue bad = new SlowWriteQueue(tx, new SlowWriteQueue.Executor() {
            @Override
            public void execute(SlowWriteQueue.Kind kind, int device, int arg, double value) {
                throw new IllegalStateException("bus");
            }
        });
        bad.offer(SlowWriteQueue.Kind.PINPOINT_SETTINGS, 0, 0, 0);
        bad.beginLoop();
        assertTrue(bad.runOne());
        assertEquals(1, bad.failed());
    }
}
