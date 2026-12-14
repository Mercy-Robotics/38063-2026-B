package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** TEST-PLAN.md 4.3: edge-triggered (one line on raise, one on clear); levels sorted; the event ring. */
public class AlertsTest {
    @Test
    public void oneLineOnRaiseAndOneOnClear() {
        Alerts a = new Alerts();
        int id = a.register("EH_LOST", Alerts.Level.ERROR);
        a.setLoop(7);
        for (int i = 0; i < 50; i++) {
            a.raise(id);
        }
        assertEquals(1, a.eventTotal());
        assertTrue(a.isActive(id));
        a.setLoop(9);
        a.set(id, false);
        a.set(id, false);
        assertEquals(2, a.eventTotal());
        assertFalse(a.isActive(id));
        assertEquals(id, a.eventId(0));
        assertTrue(a.eventRaised(0));
        assertEquals(7, a.eventLoop(0));
        assertFalse(a.eventRaised(1));
        assertEquals(9, a.eventLoop(1));
    }

    @Test
    public void registeringTheSameNameGivesTheSameId() {
        Alerts a = new Alerts();
        int x = a.register("LONG_GAP", Alerts.Level.WARNING);
        assertEquals(x, a.register("LONG_GAP", Alerts.Level.WARNING));
        assertEquals(1, a.size());
        assertEquals(x, a.find("LONG_GAP"));
        assertEquals(-1, a.find("NOPE"));
    }

    @Test
    public void activeAlertsAreSortedMostSevereFirst() {
        Alerts a = new Alerts();
        int info = a.register("I", Alerts.Level.INFO);
        int warn1 = a.register("W1", Alerts.Level.WARNING);
        int err = a.register("E", Alerts.Level.ERROR);
        int warn2 = a.register("W2", Alerts.Level.WARNING);
        assertNull(a.highestActive());
        a.raise(info);
        a.raise(warn2);
        a.raise(err);
        a.raise(warn1);
        int[] out = new int[8];
        assertEquals(4, a.activeSorted(out));
        assertEquals(err, out[0]);
        assertEquals(warn1, out[1]);
        assertEquals(warn2, out[2]);
        assertEquals(info, out[3]);
        assertEquals(Alerts.Level.ERROR, a.highestActive());
    }

    @Test
    public void theRingKeepsTheNewestEvents() {
        Alerts a = new Alerts();
        int id = a.register("X", Alerts.Level.INFO);
        for (int i = 0; i < Alerts.EVENT_CAPACITY * 2; i++) {
            a.setLoop(i);
            a.set(id, i % 2 == 0);
        }
        assertEquals(Alerts.EVENT_CAPACITY, a.eventCount());
        assertEquals(Alerts.EVENT_CAPACITY, a.eventLoop(0));
        assertEquals(Alerts.EVENT_CAPACITY * 2 - 1, a.eventLoop(Alerts.EVENT_CAPACITY - 1));
    }

    @Test
    public void detailIsKeptFromTheRaisingEdge() {
        Alerts a = new Alerts();
        int id = a.register("PHASE_READ", Alerts.Level.ERROR);
        a.raise(id, "first");
        a.raise(id, "second");
        assertEquals("first", a.detail(id));
        a.resetOpMode();
        assertFalse(a.isActive(id));
        assertNull(a.detail(id));
    }
}
