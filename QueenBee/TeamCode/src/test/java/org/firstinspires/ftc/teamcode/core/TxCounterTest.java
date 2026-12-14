package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** TEST-PLAN.md 4.3: exact counts by kind, reset per loop, the ordered list, and the cumulative totals. */
public class TxCounterTest {
    @Test
    public void countsByKindAndResetsEachLoop() {
        TxCounter tx = new TxCounter();
        tx.beginLoop();
        tx.add(TxKind.BULK, 0);
        tx.add(TxKind.BULK, 1);
        tx.add(TxKind.I2C_READ, 7);
        for (int i = 0; i < 4; i++) {
            tx.add(TxKind.WRITE, i);
        }
        tx.add(TxKind.SLOW_WRITE);
        assertEquals(2, tx.txOf(TxKind.BULK));
        assertEquals(1, tx.txOf(TxKind.I2C_READ));
        assertEquals(4, tx.txOf(TxKind.WRITE));
        assertEquals(1, tx.txOf(TxKind.SLOW_WRITE));
        assertEquals(0, tx.txOf(TxKind.EH_PROBE));
        assertEquals(8, tx.txTotal());
        assertEquals(8, tx.txListSize());
        assertEquals(TxKind.I2C_READ, tx.txListKind(2));
        assertEquals(7, tx.txListDevice(2));
        assertEquals(TxCounter.NO_DEVICE, tx.txListDevice(7));

        tx.beginLoop();
        assertEquals(0, tx.txTotal());
        assertEquals(0, tx.txOf(TxKind.BULK));
        assertEquals(0, tx.txListSize());
        tx.add(TxKind.BULK);
        assertEquals(3, tx.txCumulative(TxKind.BULK));
        assertEquals(2, tx.txLoops());
    }

    @Test
    public void theListStopsAtItsCapacityButTheCountsDoNot() {
        TxCounter tx = new TxCounter();
        tx.beginLoop();
        for (int i = 0; i < TxCounter.LIST_CAPACITY + 10; i++) {
            tx.add(TxKind.WRITE, i);
        }
        assertEquals(TxCounter.LIST_CAPACITY + 10, tx.txTotal());
        assertEquals(TxCounter.LIST_CAPACITY, tx.txListSize());
    }
}
