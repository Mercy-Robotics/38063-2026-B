package org.firstinspires.ftc.teamcode.logging;

import java.util.Calendar;
import java.util.Locale;
import java.util.TimeZone;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The hub log's file name, {@code qb-<yyyyMMdd>-<HHmmss>-<kind>[-<n>].wpilog}: the hub clock's date and time at INIT in the
 * hub's time zone, the OpMode kind, and a number from 2 up when the name exists already. Names sort in time order. The
 * caller reads the clock and passes it in.
 */
public final class HubLogName {
    private HubLogName() {
    }

    public static final String PREFIX = "qb-";
    public static final String EXT = ".wpilog";

    private static final Pattern NAME = Pattern.compile("qb-(\\d{8})-(\\d{6})-([a-z]+)(?:-(\\d+))?\\.wpilog");

    public static String kind(MatchInputs.Kind k) {
        return k.name().toLowerCase(Locale.ROOT);
    }

    /** Number {@code n} 1 has no suffix. */
    public static String name(long epochMs, TimeZone tz, MatchInputs.Kind kind, int n) {
        Calendar c = Calendar.getInstance(tz, Locale.ROOT);
        c.setTimeInMillis(epochMs);
        return String.format(Locale.ROOT, "%s%04d%02d%02d-%02d%02d%02d-%s%s%s", PREFIX, c.get(Calendar.YEAR),
                c.get(Calendar.MONTH) + 1, c.get(Calendar.DAY_OF_MONTH), c.get(Calendar.HOUR_OF_DAY),
                c.get(Calendar.MINUTE), c.get(Calendar.SECOND), kind(kind), n > 1 ? "-" + n : "", EXT);
    }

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

    /** Null for any other file. */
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

    /** The name's date-time (ms) read in {@code tz}, the zone that wrote it. */
    public static long epochMs(Parsed p, TimeZone tz) {
        long local = (p.seconds + 946_684_800L) * 1000L;
        return local - tz.getOffset(local - tz.getRawOffset());
    }
}
