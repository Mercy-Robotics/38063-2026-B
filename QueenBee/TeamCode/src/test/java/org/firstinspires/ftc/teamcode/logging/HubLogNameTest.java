package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Calendar;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.TimeZone;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.MatchInputs;

/** The hub log's name in the hub's time zone, its parse, and that names sort in time order. */
public class HubLogNameTest {
    private static final TimeZone TZ = TimeZone.getTimeZone("UTC");

    private static long at(int y, int mo, int d, int h, int mi, int s) {
        Calendar c = Calendar.getInstance(TZ, Locale.ROOT);
        c.clear();
        c.set(y, mo - 1, d, h, mi, s);
        return c.getTimeInMillis();
    }

    @Test
    public void namesCarryTheLocalDateTimeAndTheKind() {
        long t = at(2026, 12, 15, 14, 32, 5);
        assertEquals("qb-20261215-143205-auto.wpilog", HubLogName.name(t, TZ, MatchInputs.Kind.AUTO, 1));
        assertEquals("qb-20261215-143205-teleop.wpilog", HubLogName.name(t, TZ, MatchInputs.Kind.TELEOP, 1));
        assertEquals("qb-20261215-143205-teleop-2.wpilog", HubLogName.name(t, TZ, MatchInputs.Kind.TELEOP, 2));
        assertEquals("qb-20261215-143205-pit.wpilog", HubLogName.name(t, TZ, MatchInputs.Kind.PIT, 1));
        assertEquals("qb-20261215-143205-tuning.wpilog", HubLogName.name(t, TZ, MatchInputs.Kind.TUNING, 1));
        assertEquals("the hub's own zone", "qb-20261215-153205-auto.wpilog",
                HubLogName.name(t, TimeZone.getTimeZone("GMT+01:00"), MatchInputs.Kind.AUTO, 1));
        HubLogName.Parsed p = HubLogName.parse(HubLogName.name(t, TimeZone.getTimeZone("GMT+01:00"),
                MatchInputs.Kind.AUTO, 1));
        assertEquals("read back in the zone that wrote it", t,
                HubLogName.epochMs(p, TimeZone.getTimeZone("GMT+01:00")));
        assertEquals(t, HubLogName.epochMs(HubLogName.parse("qb-20261215-143205-auto.wpilog"), TZ));
        assertTrue(LogFolder.isLog(HubLogName.name(t, TZ, MatchInputs.Kind.AUTO, 1)));
    }

    @Test
    public void parseReadsItsOwnNamesOnly() {
        HubLogName.Parsed p = HubLogName.parse("qb-20261215-143205-teleop-3.wpilog");
        assertNotNull(p);
        assertEquals("teleop", p.kind);
        assertEquals(3, p.n);
        HubLogName.Parsed q = HubLogName.parse("qb-20261215-143305-auto.wpilog");
        assertEquals(1, q.n);
        assertEquals(60, q.seconds - p.seconds);
        assertNull(HubLogName.parse("qb-teleop-0001.wpilog")); // the older numbered names
        assertNull(HubLogName.parse("qb-20261315-143205-auto.wpilog")); // month 13
        assertNull(HubLogName.parse("qb-20261215-143205-auto.wpilog.tmp"));
        assertNull(HubLogName.parse("robotControllerLog.txt"));
    }

    @Test
    public void nameOrderIsTimeOrder() {
        List<String> names = new ArrayList<>();
        long t = at(2026, 12, 31, 23, 59, 50);
        for (int i = 0; i < 40; i++) {
            names.add(HubLogName.name(t + i * 7_000L, TZ, i % 2 == 0 ? MatchInputs.Kind.AUTO : MatchInputs.Kind.TELEOP,
                    1));
        }
        List<String> sorted = new ArrayList<>(names);
        Collections.sort(sorted);
        assertEquals("across the new year too", names, sorted);
    }
}
