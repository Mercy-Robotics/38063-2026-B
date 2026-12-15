package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/**
 * M5-PLAN.md 1.1 {@code BallQueueTest}: up to 4 typed balls in physical order (head = at the gate, fired next), each with
 * its entry time and source; UNKNOWN kept as a ball; never a 5th (G407); the fixed-size log record round-trips.
 */
public class BallQueueTest {
    @Test
    public void ballsKeepTheirPhysicalOrder() {
        BallQueue q = new BallQueue();
        assertTrue(q.isEmpty());
        assertNull(q.head());
        assertTrue(q.addAtMouth(BallType.POLLEN, 1.0, BallQueue.Source.S1));
        assertTrue(q.addAtMouth(BallType.OWN_NECTAR, 2.0, BallQueue.Source.POCKET));
        assertTrue(q.addAtMouth(BallType.UNKNOWN, 3.0, BallQueue.Source.S1));
        assertEquals(3, q.size());
        assertSame("the first in is at the gate", BallType.POLLEN, q.head());
        assertSame(BallType.UNKNOWN, q.type(2));
        assertEquals(2.0, q.entryS(1), 0.0);
        assertSame(BallQueue.Source.POCKET, q.source(1));
        assertSame(BallType.POLLEN, q.removeHead());
        assertSame(BallType.OWN_NECTAR, q.head());
        assertEquals(2.0, q.entryS(0), 0.0);
        assertSame(BallQueue.Source.POCKET, q.source(0));
        assertSame(BallType.UNKNOWN, q.type(1));
        assertNull("off the queue", q.type(2));
        assertTrue(Double.isNaN(q.entryS(2)));
        assertNull(q.source(-1));
    }

    @Test
    public void neverAFifthBall() {
        BallQueue q = new BallQueue();
        for (int i = 0; i < BallQueue.CAPACITY; i++) {
            assertTrue(q.addAtMouth(BallType.POLLEN, i, BallQueue.Source.S1));
        }
        assertTrue(q.isFull());
        assertEquals(4, BallQueue.CAPACITY);
        assertFalse("G407: a 5th is refused", q.addAtMouth(BallType.OWN_NECTAR, 9.0, BallQueue.Source.S1));
        assertEquals(4, q.size());
        assertSame(BallType.POLLEN, q.type(3));
    }

    @Test
    public void unknownIsKeptAsABall() {
        BallQueue q = new BallQueue();
        q.addAtMouth(null, 0.0, null);
        assertEquals(1, q.size());
        assertSame("a null type is UNKNOWN", BallType.UNKNOWN, q.head());
        assertSame("a null source is S1", BallQueue.Source.S1, q.source(0));
        assertEquals(1, q.unknownCount());
        assertTrue("typing recovery types the head", q.setType(0, BallType.POLLEN));
        assertEquals(0, q.unknownCount());
        assertFalse(q.setType(1, BallType.POLLEN));
        assertFalse(q.setType(0, null));
    }

    @Test
    public void aReverseTakesTheMouthBall() {
        BallQueue q = new BallQueue();
        q.addAtMouth(BallType.POLLEN, 0.0, BallQueue.Source.S1);
        q.addAtMouth(BallType.OPPONENT_NECTAR, 0.5, BallQueue.Source.S1);
        assertSame("REJECT pushes the opponent NECTAR back out", BallType.OPPONENT_NECTAR, q.removeAtMouth());
        assertSame(BallType.POLLEN, q.head());
        assertSame(BallType.POLLEN, q.removeAtMouth());
        assertNull(q.removeAtMouth());
        assertNull(q.removeHead());
    }

    @Test
    public void fillUnknownSeedsTheInitEntry() {
        BallQueue q = new BallQueue();
        q.addAtMouth(BallType.POLLEN, 0.0, BallQueue.Source.S1);
        q.fillUnknown(3, 0.25, BallQueue.Source.DRIVER);
        assertEquals(3, q.size());
        assertEquals(3, q.unknownCount());
        assertSame(BallQueue.Source.DRIVER, q.source(2));
        q.fillUnknown(9, 0.0, BallQueue.Source.DRIVER);
        assertEquals("clamped to 4", 4, q.size());
        q.fillUnknown(-1, 0.0, BallQueue.Source.DRIVER);
        assertTrue(q.isEmpty());
    }

    @Test
    public void lettersShowThePhysicalOrder() {
        BallQueue q = new BallQueue();
        q.addAtMouth(BallType.POLLEN, 0.0, BallQueue.Source.S1);
        q.addAtMouth(BallType.OWN_NECTAR, 0.0, BallQueue.Source.S1);
        q.addAtMouth(BallType.UNKNOWN, 0.0, BallQueue.Source.S1);
        StringBuilder sb = new StringBuilder();
        q.appendLetters(sb);
        assertEquals("P N ? .", sb.toString());
    }

    @Test
    public void theLogRecordRoundTripsInAFixedSize() {
        BallQueue empty = new BallQueue();
        BallQueue q = new BallQueue();
        q.addAtMouth(BallType.OWN_NECTAR, 1.25, BallQueue.Source.HANDOFF);
        q.addAtMouth(BallType.UNKNOWN, 2.5, BallQueue.Source.FLOWER);
        LogRecord a = new LogRecord();
        empty.write(a);
        LogRecord b = new LogRecord();
        q.write(b);
        assertEquals("fixed size", a.length(), b.length());
        assertEquals(4 + BallQueue.CAPACITY * (1 + 8 + 1), b.length());
        b.flip();
        BallQueue back = new BallQueue();
        back.addAtMouth(BallType.POLLEN, 9.0, BallQueue.Source.S1);
        back.read(b);
        assertEquals(2, back.size());
        assertSame(BallType.OWN_NECTAR, back.head());
        assertSame(BallQueue.Source.HANDOFF, back.source(0));
        assertEquals(2.5, back.entryS(1), 0.0);
        assertSame(BallQueue.Source.FLOWER, back.source(1));
        LogRecord c = new LogRecord();
        back.write(c);
        b.rewind();
        assertArrayEquals(Arrays.copyOf(b.bytes(), b.length()), Arrays.copyOf(c.bytes(), c.length()));
    }

    @Test
    public void copyFromCopiesEverySlot() {
        BallQueue q = new BallQueue();
        q.addAtMouth(BallType.POLLEN, 1.0, BallQueue.Source.PRELOAD);
        BallQueue c = new BallQueue();
        c.fillUnknown(4, 0.0, BallQueue.Source.DRIVER);
        c.copyFrom(q);
        assertEquals(1, c.size());
        assertSame(BallQueue.Source.PRELOAD, c.source(0));
        c.removeHead();
        assertEquals("a copy, not a view", 1, q.size());
    }
}
