package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Calendar;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.TimeZone;

/**
 * {@code HubLogNameTest} (docs/SIM-VIEW.md 6 and 7): the hub log's name ({@code qb-<yyyyMMdd>-<HHmmss>-<kind>[-n].wpilog},
 * in the hub's default time zone), its parse, time order, and Queen Bee's pairing rule: each AUTO file pairs with the
 * last TELEOP file before the next AUTO within {@link HubLogName#PAIR_WINDOW_S}, skipping pit and tuning files.
 */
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
        List<String> timed = new ArrayList<>();
        for (HubLogName.Parsed p : HubLogName.inTimeOrder(sorted)) {
            timed.add(p.name);
        }
        assertEquals("across the new year too", names, timed);
    }

    @Test
    public void eachAutoPairsWithTheLastTeleopBeforeTheNextAuto() {
        long m1 = at(2026, 12, 15, 9, 10, 0);
        String a1 = HubLogName.name(m1, TZ, MatchInputs.Kind.AUTO, 1);
        String t1 = HubLogName.name(m1 + 4 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1); // INIT on the field, then AUTO
        String practice = HubLogName.name(m1 + 30 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1); // no AUTO before it
        long m2 = m1 + 60 * 60_000L;
        String a2 = HubLogName.name(m2, TZ, MatchInputs.Kind.AUTO, 1);
        String t2 = HubLogName.name(m2 + 45_000L, TZ, MatchInputs.Kind.TELEOP, 1);
        String a3 = HubLogName.name(m2 + 2 * 3600_000L, TZ, MatchInputs.Kind.AUTO, 1); // a pit run between: skipped
        String pit = HubLogName.name(m2 + 2 * 3600_000L + 60_000L, TZ, MatchInputs.Kind.PIT, 1);
        String t3 = HubLogName.name(m2 + 2 * 3600_000L + 120_000L, TZ, MatchInputs.Kind.TELEOP, 1);
        String a4 = HubLogName.name(m2 + 4 * 3600_000L, TZ, MatchInputs.Kind.AUTO, 1); // too long before its TELEOP
        String t4 = HubLogName.name(m2 + 4 * 3600_000L + (long) (HubLogName.PAIR_WINDOW_S * 1000) + 1000L, TZ,
                MatchInputs.Kind.TELEOP, 1);
        List<String> names = new ArrayList<>(Arrays.asList(t4, pit, "robotControllerLog.txt", a1, t2, practice, a3,
                t1, a2, t3, a4, "qb-teleop-0001.wpilog"));
        List<String[]> pairs = HubLogName.pairs(names);
        assertEquals(3, pairs.size());
        assertEquals("newest match first", a3, pairs.get(0)[0]);
        assertEquals("past the pit run", t3, pairs.get(0)[1]);
        assertEquals(a2, pairs.get(1)[0]);
        assertEquals(t2, pairs.get(1)[1]);
        assertEquals(a1, pairs.get(2)[0]);
        assertEquals("the practice TELEOP is outside the window", t1, pairs.get(2)[1]);
    }

    @Test
    public void aTeleopInitAgainReplacesTheAbortedOne() {
        long m = at(2026, 12, 15, 9, 0, 0);
        String a = HubLogName.name(m, TZ, MatchInputs.Kind.AUTO, 1);
        String aborted = HubLogName.name(m + 3 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1); // INIT, stopped
        String tuning = HubLogName.name(m + 4 * 60_000L, TZ, MatchInputs.Kind.TUNING, 1);
        String real = HubLogName.name(m + 5 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1); // INIT again: the match
        String next = HubLogName.name(m + 8 * 60_000L, TZ, MatchInputs.Kind.AUTO, 1); // the next match's AUTO
        String late = HubLogName.name(m + 9 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1);
        List<String[]> pairs = HubLogName.pairs(Arrays.asList(late, real, tuning, a, next, aborted));
        assertEquals(2, pairs.size());
        assertEquals(next, pairs.get(0)[0]);
        assertEquals("a TELEOP after the next AUTO belongs to it", late, pairs.get(0)[1]);
        assertEquals(a, pairs.get(1)[0]);
        assertEquals("the last TELEOP before the next AUTO", real, pairs.get(1)[1]);
    }

    @Test
    public void aPitRunBetweenDoesNotBreakThePair() {
        long m = at(2026, 12, 15, 9, 0, 0);
        String a = HubLogName.name(m, TZ, MatchInputs.Kind.AUTO, 1);
        String pit = HubLogName.name(m + 60_000L, TZ, MatchInputs.Kind.PIT, 1);
        String t = HubLogName.name(m + 2 * 60_000L, TZ, MatchInputs.Kind.TELEOP, 1);
        List<String[]> pairs = HubLogName.pairs(Arrays.asList(t, pit, a));
        assertEquals(1, pairs.size());
        assertEquals(a, pairs.get(0)[0]);
        assertEquals(t, pairs.get(0)[1]);
        assertEquals("an AUTO alone pairs with nothing", 0, HubLogName.pairs(Arrays.asList(a, pit)).size());
    }

    @Test
    public void theWindowEdgeStillPairs() {
        long t = at(2026, 12, 15, 9, 0, 0);
        String a = HubLogName.name(t, TZ, MatchInputs.Kind.AUTO, 1);
        String b = HubLogName.name(t + (long) (HubLogName.PAIR_WINDOW_S * 1000), TZ, MatchInputs.Kind.TELEOP, 1);
        assertEquals(1, HubLogName.pairs(Arrays.asList(b, a)).size());
        String same = HubLogName.name(t, TZ, MatchInputs.Kind.TELEOP, 2); // same second, numbered after the AUTO
        assertEquals(1, HubLogName.pairs(Arrays.asList(same, a)).size());
    }
}
