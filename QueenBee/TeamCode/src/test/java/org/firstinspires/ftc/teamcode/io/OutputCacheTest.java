package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.junit.Test;

/** ARCHITECTURE.md 5.6 (G3): threshold skip, exact 0 always sent, keep-alive round robin, dirty marks, quarantine skip. */
public class OutputCacheTest {
    private final TxCounter tx = new TxCounter();
    private final OutputCache cache = new OutputCache(tx, 8);

    @Test
    public void firstValueIsSentThenChangesWithinTheThresholdAreSkipped() {
        int m = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 0);
        tx.beginLoop();
        cache.beginLoop(1);
        assertTrue(cache.shouldSend(m, 0.5));
        assertFalse(cache.shouldSend(m, 0.504));
        assertFalse(cache.shouldSend(m, 0.4951));
        assertTrue(cache.shouldSend(m, 0.5051));
        assertEquals(2, tx.txOf(TxKind.WRITE));
        assertEquals(0.5051, cache.lastSent(m), 0.0);
    }

    @Test
    public void anExactZeroIsAlwaysSentTheSameLoop() {
        int m = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, 3);
        cache.beginLoop(1);
        assertTrue(cache.shouldSend(m, 0.003));
        assertTrue("0 after 0.003 is inside the threshold but must still go out", cache.shouldSend(m, 0.0));
        assertFalse("0 after 0 is not sent again", cache.shouldSend(m, 0.0));
        assertTrue(cache.shouldSend(m, -0.003 - 0.0021));
        assertTrue(cache.shouldSend(m, -0.0));
    }

    @Test
    public void servoThresholdIsFiner() {
        int s = cache.register(OutputCache.HUB_CH, OutputCache.SERVO_THRESHOLD, 4);
        cache.beginLoop(1);
        assertTrue(cache.shouldSend(s, 0.40));
        assertFalse(cache.shouldSend(s, 0.4009));
        assertTrue(cache.shouldSend(s, 0.4011));
    }

    @Test
    public void keepAliveResendsOneChannelEveryFifthLoopRoundRobin() {
        int a = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 0);
        int b = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 1);
        int c = cache.register(OutputCache.HUB_EH, OutputCache.SERVO_THRESHOLD, 2);
        cache.beginLoop(1);
        cache.shouldSend(a, 0.2);
        cache.shouldSend(b, 0.3);
        cache.shouldSend(c, 0.4);
        int[] resent = new int[3];
        for (long loop = 2; loop <= 31; loop++) {
            tx.beginLoop();
            cache.beginLoop(loop);
            int sent = 0;
            if (cache.shouldSend(a, 0.2)) {
                resent[a]++;
                sent++;
            }
            if (cache.shouldSend(b, 0.3)) {
                resent[b]++;
                sent++;
            }
            if (cache.shouldSend(c, 0.4)) {
                resent[c]++;
                sent++;
            }
            assertEquals("loop " + loop, loop % OutputCache.KEEP_ALIVE_PERIOD == 0 ? 1 : 0, sent);
            assertEquals(sent, tx.txOf(TxKind.WRITE));
        }
        assertEquals(2, resent[a]);
        assertEquals(2, resent[b]);
        assertEquals(2, resent[c]);
    }

    @Test
    public void dirtyChannelsAreSentWhateverTheirValue() {
        int a = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, 0);
        int b = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 1);
        cache.beginLoop(1);
        cache.shouldSend(a, 0.0);
        cache.shouldSend(b, 0.0);
        cache.markHubDirty(OutputCache.HUB_EH);
        assertTrue(cache.dirty(a));
        assertFalse(cache.dirty(b));
        assertTrue("a dirty exact zero is re-sent", cache.shouldSend(a, 0.0));
        assertFalse(cache.shouldSend(b, 0.0));
        assertFalse(cache.dirty(a));
        cache.markDirty(b);
        assertTrue(cache.shouldSend(b, 0.0));
    }

    @Test
    public void aQuarantinedHubSendsNothingAndCountsTheSkips() {
        int eh = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, 0);
        int ch = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 1);
        cache.setQuarantined(OutputCache.HUB_EH, true);
        tx.beginLoop();
        cache.beginLoop(1);
        assertFalse(cache.shouldSend(eh, 0.7));
        assertFalse(cache.shouldSend(eh, 0.0));
        assertTrue(cache.shouldSend(ch, 0.7));
        assertEquals(2, cache.skipped(eh));
        assertEquals(2, cache.skippedTotal());
        assertEquals(1, tx.txOf(TxKind.WRITE));
        cache.setQuarantined(OutputCache.HUB_EH, false);
        assertTrue(cache.shouldSend(eh, 0.7));
    }

    @Test
    public void nanAndInfinityAreNeverSent() {
        int m = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 0);
        cache.beginLoop(1);
        assertFalse(cache.shouldSend(m, Double.NaN));
        assertFalse(cache.shouldSend(m, Double.POSITIVE_INFINITY));
        assertTrue(Double.isNaN(cache.lastSent(m)));
    }
}
