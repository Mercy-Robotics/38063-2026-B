package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** TEST-PLAN.md 4.3: p50, p95, p99, max on known series; overruns; the overrun record keeps the transaction list. */
public class LoopTimerTest {
    private static final long MS = 1_000_000L;

    @Test
    public void percentilesOnAKnownSeries() {
        LoopTimer t = new LoopTimer(new TestClock());
        for (int ms = 1; ms <= 100; ms++) {
            t.addPeriod(ms * MS + MS / 2); // 1.5 ms ... 100.5 ms, bins 1 ... 100
        }
        assertEquals(50, t.p50Ms());
        assertEquals(95, t.p95Ms());
        assertEquals(99, t.p99Ms());
        assertEquals(100 * MS + MS / 2, t.maxNs());
        assertEquals(100, t.samples());
        assertEquals(81, t.softOverruns()); // over 20 ms: 20.5 ... 100.5
        assertEquals(61, t.hardOverruns()); // over 40 ms: 40.5 ... 100.5
    }

    @Test
    public void exactly20And40AreNotOverruns() {
        LoopTimer t = new LoopTimer(new TestClock());
        t.addPeriod(20 * MS);
        t.addPeriod(40 * MS);
        assertEquals(1, t.softOverruns());
        assertEquals(0, t.hardOverruns());
        t.addPeriod(40 * MS + 1);
        assertEquals(1, t.hardOverruns());
        assertTrue(t.lastWasHardOverrun());
    }

    @Test
    public void longLoopsLandInTheLastBin() {
        LoopTimer t = new LoopTimer(new TestClock());
        t.addPeriod(5_000 * MS);
        assertEquals(LoopTimer.BINS - 1, t.p50Ms());
        assertEquals(5_000 * MS, t.maxNs());
    }

    @Test
    public void sectionTimesSlowestSectionAndTheOverrunRecord() {
        TestClock c = new TestClock();
        LoopTimer t = new LoopTimer(c);
        TxCounter tx = new TxCounter();

        c.nanos = 0;
        t.beginLoop();
        loop(t, c, tx, 1 * MS, 3);
        assertEquals(-1, t.overrunLoop());

        c.nanos = 45 * MS; // this period: 45 ms, a hard overrun
        t.beginLoop();
        assertTrue(t.lastWasHardOverrun());
        c.nanoStepNs = 0;
        t.begin(LoopSection.READ);
        c.nanos += 7 * MS;
        t.end(LoopSection.READ);
        t.begin(LoopSection.WRITE);
        c.nanos += 2 * MS;
        t.end(LoopSection.WRITE);
        tx.beginLoop();
        tx.add(TxKind.BULK, 0);
        tx.add(TxKind.I2C_READ, 3);
        tx.add(TxKind.WRITE, 9);
        t.endLoop(1, tx);
        assertEquals(LoopSection.READ, t.lastSlowest());
        assertEquals(1, t.overrunLoop());
        assertEquals(45 * MS, t.overrunPeriodNs());
        assertEquals(LoopSection.READ, t.overrunSlowest());
        assertEquals(3, t.overrunTxCount());
        assertEquals(3, t.overrunTxTotal());
        assertEquals(TxKind.I2C_READ, t.overrunTxKind(1));
        assertEquals(9, t.overrunTxDevice(2));
        assertEquals(9 * MS, t.lastReadToWriteNs());
        assertEquals(1 * MS * 1e-9, t.readToWriteMedianS(), 1e-12); // lower middle of {1 ms, 9 ms}
    }

    @Test
    public void readToWriteAndPeriodMediansUseEarlierLoops() {
        LoopTimer t = new LoopTimer(new TestClock());
        assertEquals(0.0, t.readToWriteMedianS(), 0.0);
        assertEquals(0.0, t.periodMedianS(), 0.0);
        t.addPeriod(10 * MS);
        t.addPeriod(30 * MS);
        t.addPeriod(20 * MS);
        assertEquals(0.020, t.periodMedianS(), 1e-12);
        assertFalse(t.lastWasHardOverrun());
    }

    private static void loop(LoopTimer t, TestClock c, TxCounter tx, long sectionNs, int sections) {
        c.nanoStepNs = 0;
        for (int i = 0; i < sections; i++) {
            LoopSection s = LoopSection.values()[i];
            t.begin(s);
            c.nanos += sectionNs;
            t.end(s);
        }
        tx.beginLoop();
        t.endLoop(0, tx);
    }
}
