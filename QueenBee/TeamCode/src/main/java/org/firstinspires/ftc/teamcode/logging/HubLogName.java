package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.io.MatchInputs;

import java.util.ArrayList;
import java.util.Calendar;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.TimeZone;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The hub log's file name and the rule that pairs the AUTO and TELEOP files of one match (docs/SIM-VIEW.md 6 and 7):
 * <pre>
 * qb-&lt;yyyyMMdd&gt;-&lt;HHmmss&gt;-&lt;kind&gt;[-&lt;n&gt;].wpilog      e.g. qb-20261215-143205-auto.wpilog
 * </pre>
 * The date and time are the hub clock's when the OpMode's INIT opened the log, in the hub's default time zone (which may
 * be UTC); {@code kind} is the OpMode kind ({@code auto}, {@code teleop}, {@code pit}, {@code tuning}, also the header's
 * {@code kind}, {@link LogMetadata#kind}); {@code -<n>} (2 and up) only when a file of that name already exists. Names
 * sort in time order, so "newest first" is the reverse name order.
 * <p>
 * <b>Pairing</b> ({@link #pairs}): taking the names in time order, each {@code auto} file pairs with the last
 * {@code teleop} file before the next {@code auto} file whose date-time is at most {@link #PAIR_WINDOW_S} later;
 * {@code pit} and {@code tuning} files in between are skipped. At an event the AUTO OpMode is INIT'd on the field, runs
 * 30 s, and the TELEOP OpMode is INIT'd in the transition, so the two are a few minutes apart; a TELEOP INIT'd again
 * after a stop replaces the aborted one, and a practice TELEOP with no AUTO before it stands alone. The name format and
 * this rule are Queen Bee's; Kinetic's support for pairing hub logs is pending (docs/SIM-VIEW.md 6).
 * <p>
 * Pure: the caller reads the clock (once, at INIT) and passes it in. Allocates (INIT and laptop tools only).
 */
public final class HubLogName {
    private HubLogName() {
    }

    public static final String PREFIX = "qb-";
    public static final String EXT = ".wpilog";

    /**
     * The longest time from an AUTO file's INIT to the TELEOP file's INIT that still pairs them [est]: robots can sit in
     * INIT on the field for minutes before the match starts, then 30 s of AUTO and the transition.
     */
    public static final double PAIR_WINDOW_S = 900.0;

    private static final Pattern NAME = Pattern.compile("qb-(\\d{8})-(\\d{6})-([a-z]+)(?:-(\\d+))?\\.wpilog");

    /** The kind token of a file name. */
    public static String kind(MatchInputs.Kind k) {
        return k.name().toLowerCase(Locale.ROOT);
    }

    /** The file name for an INIT at {@code epochMs} in {@code tz}, number {@code n} (1 = no suffix). */
    public static String name(long epochMs, TimeZone tz, MatchInputs.Kind kind, int n) {
        Calendar c = Calendar.getInstance(tz, Locale.ROOT);
        c.setTimeInMillis(epochMs);
        return String.format(Locale.ROOT, "%s%04d%02d%02d-%02d%02d%02d-%s%s%s", PREFIX, c.get(Calendar.YEAR),
                c.get(Calendar.MONTH) + 1, c.get(Calendar.DAY_OF_MONTH), c.get(Calendar.HOUR_OF_DAY),
                c.get(Calendar.MINUTE), c.get(Calendar.SECOND), kind(kind), n > 1 ? "-" + n : "", EXT);
    }

    /** A parsed file name. */
    public static final class Parsed {
        public final String name;
        /** Seconds since 2000-01-01 of the name's date-time (read as UTC; only differences matter). */
        public final long seconds;
        public final String kind;
        /** 1 without a suffix. */
        public final int n;

        Parsed(String name, long seconds, String kind, int n) {
            this.name = name;
            this.seconds = seconds;
            this.kind = kind;
            this.n = n;
        }
    }

    /** The parts of a hub log name, or null for any other file. */
    public static Parsed parse(String fileName) {
        Matcher m = NAME.matcher(fileName);
        if (!m.matches()) {
            return null;
        }
        String d = m.group(1);
        String t = m.group(2);
        Calendar c = Calendar.getInstance(TimeZone.getTimeZone("UTC"), Locale.ROOT);
        c.clear();
        c.setLenient(false);
        try {
            c.set(Integer.parseInt(d.substring(0, 4)), Integer.parseInt(d.substring(4, 6)) - 1,
                    Integer.parseInt(d.substring(6, 8)), Integer.parseInt(t.substring(0, 2)),
                    Integer.parseInt(t.substring(2, 4)), Integer.parseInt(t.substring(4, 6)));
            long s = c.getTimeInMillis() / 1000L - 946_684_800L;
            return new Parsed(fileName, s, m.group(3), m.group(4) == null ? 1 : Integer.parseInt(m.group(4)));
        } catch (IllegalArgumentException e) {
            return null; // not a real date (month 13 and the like)
        }
    }

    /** The epoch time (ms) of a parsed name's date-time read in {@code tz} (the zone that wrote it). */
    public static long epochMs(Parsed p, TimeZone tz) {
        long local = (p.seconds + 946_684_800L) * 1000L;
        return local - tz.getOffset(local - tz.getRawOffset());
    }

    /** Hub log names in time order (oldest first); other names are left out. */
    public static List<Parsed> inTimeOrder(List<String> names) {
        List<Parsed> out = new ArrayList<>();
        for (String s : names) {
            Parsed p = parse(s);
            if (p != null) {
                out.add(p);
            }
        }
        Collections.sort(out, (a, b) -> a.seconds != b.seconds ? Long.compare(a.seconds, b.seconds)
                : a.n != b.n ? Integer.compare(a.n, b.n) : a.name.compareTo(b.name));
        return out;
    }

    /**
     * The pairing rule: for each AUTO file that pairs, {@code {autoName, teleopName}}, newest match first. Names that are
     * not hub log names are ignored.
     */
    public static List<String[]> pairs(List<String> names) {
        List<Parsed> t = inTimeOrder(names);
        List<String[]> out = new ArrayList<>();
        for (int i = t.size() - 1; i >= 0; i--) {
            Parsed auto = t.get(i);
            if (!"auto".equals(auto.kind)) {
                continue;
            }
            Parsed tele = null;
            for (int j = i + 1; j < t.size() && !"auto".equals(t.get(j).kind); j++) {
                Parsed c = t.get(j);
                if ("teleop".equals(c.kind) && c.seconds - auto.seconds <= PAIR_WINDOW_S) {
                    tele = c; // the last TELEOP INIT before the next AUTO wins (a re-INIT replaces an aborted one)
                }
            }
            if (tele != null) {
                out.add(new String[] {auto.name, tele.name});
            }
        }
        return out;
    }
}
