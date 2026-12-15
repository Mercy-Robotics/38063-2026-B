package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.concurrent.atomic.AtomicReference;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Assume;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.3 (`MailboxStressTest`, fast version) and M4 plan 1.1 (`MailboxTest`): the sequence-number publish is
 * never torn, the newest result is never lost, and the reader's sequence never goes backward; one thread or two.
 */
public class MailboxTest {
    /** A payload whose words all derive from its sequence number, so a torn read shows as a bad checksum. */
    static final class Payload {
        final long[] words = new long[16];
        long seq;
        long checksum;

        void fill(long s) {
            seq = s;
            long sum = 0;
            for (int i = 0; i < words.length; i++) {
                words[i] = s * 31 + i;
                sum += words[i];
            }
            checksum = sum;
        }

        boolean intact() {
            long sum = 0;
            for (int i = 0; i < words.length; i++) {
                if (words[i] != seq * 31 + i) {
                    return false;
                }
                sum += words[i];
            }
            return sum == checksum;
        }
    }

    @Test
    public void nothingBeforeTheFirstPublish() {
        Mailbox<Payload> m = new Mailbox<>(Payload::new);
        assertFalse(m.poll());
        assertEquals(0, m.readSeq());
        assertEquals(0, m.publishedSeq());
    }

    @Test
    public void pollTakesTheNewestAndOnlyOnce() {
        Mailbox<Payload> m = new Mailbox<>(Payload::new);
        for (int s = 1; s <= 3; s++) {
            m.writeSlot().fill(s);
            assertEquals(s, m.publish());
        }
        assertTrue(m.poll());
        assertEquals(3, m.readSeq());
        assertEquals(3, m.read().seq);
        assertTrue(m.read().intact());
        assertFalse("a publish is taken once", m.poll());
        assertEquals(3, m.read().seq);
    }

    @Test
    public void theReadSlotStaysStableWhileTheWriterKeepsPublishing() {
        Mailbox<Payload> m = new Mailbox<>(Payload::new);
        m.writeSlot().fill(1);
        m.publish();
        assertTrue(m.poll());
        Payload held = m.read();
        for (int s = 2; s <= 50; s++) {
            Payload w = m.writeSlot();
            assertTrue("the writer never gets the reader's slot", w != held);
            w.fill(s);
            m.publish();
            assertEquals(1, held.seq);
        }
        assertSame(held, m.read());
        assertTrue(m.poll());
        assertEquals(50, m.readSeq());
    }

    @Test
    public void twoThreadsNeverTearAndNeverGoBackward() throws Exception {
        final int handoffs = 10_000;
        final Mailbox<Payload> m = new Mailbox<>(Payload::new);
        final AtomicReference<Throwable> fail = new AtomicReference<>();
        Thread writer = new Thread(() -> {
            for (long s = 1; s <= handoffs; s++) {
                m.writeSlot().fill(s);
                m.publish();
            }
        });
        writer.start();
        long last = 0;
        long reads = 0;
        while (last < handoffs) {
            if (m.poll()) {
                Payload p = m.read();
                if (!p.intact() || p.seq != m.readSeq()) {
                    fail.set(new AssertionError("torn read at seq " + m.readSeq()));
                    break;
                }
                if (p.seq <= last) {
                    fail.set(new AssertionError("sequence went backward: " + p.seq + " after " + last));
                    break;
                }
                last = p.seq;
                reads++;
            } else {
                Thread.yield();
            }
        }
        writer.join(10_000);
        if (fail.get() != null) {
            throw new AssertionError(fail.get());
        }
        assertEquals("the newest result is never lost", handoffs, last);
        assertTrue(reads >= 1);
    }

    @Test
    public void publishAndPollAllocateNothing() {
        final Mailbox<Payload> m = new Mailbox<>(Payload::new);
        AllocMeter meter = AllocMeter.create();
        Assume.assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        final long[] s = {0};
        Runnable work = () -> {
            for (int i = 0; i < 10_000; i++) {
                m.writeSlot().seq = ++s[0];
                m.publish();
                m.poll();
            }
        };
        work.run();
        assertEquals("bytes allocated by 10,000 publish and poll pairs", 0, meter.steadyState(work, 10, null));
    }
}
