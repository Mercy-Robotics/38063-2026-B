package org.firstinspires.ftc.teamcode.logging;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.TimeZone;

/**
 * The hub log folder's disk cap (docs/SIM-VIEW.md 6): before a new log grows, the oldest Queen Bee logs are deleted
 * until the folder holds at most {@code capBytes} and {@code maxFiles} of them. Only files named like a Queen Bee log
 * ({@link HubLogName#PREFIX} ... {@link HubLogName#EXT}, the older {@code qb-<kind>-<nnnn>.wpilog} names included) are
 * counted or deleted, never the file being written, and never anything else in the folder. Oldest means the earliest
 * date-time in the name ({@link HubLogName#parse}, read in the hub's zone), which copying or touching a file never
 * changes; a name without one (the older numbered names) uses its modification time; ties go by name. Both times come
 * from the hub clock, so a run INIT'd while the hub clock was wrong (in the past) looks old and goes early [VERIFY the
 * hub clock, docs/SIM-VIEW.md 6].
 * <p>
 * Runs once on the writer thread before its first write ({@link LogWriterThread#housekeeping}), never on the loop
 * thread. The folder can pass the cap by at most the run being written.
 */
public final class LogFolder {
    private LogFolder() {
    }

    /** What one prune did. */
    public static final class Result {
        public int deleted;
        public long bytesDeleted;
        /** Deletes the file system refused. */
        public int failed;
        /** Queen Bee logs left, the kept file included. */
        public int filesLeft;
        public long bytesLeft;
    }

    /** True for a Queen Bee log file name. */
    public static boolean isLog(String name) {
        return name.startsWith(HubLogName.PREFIX) && name.endsWith(HubLogName.EXT);
    }

    /**
     * Deletes the oldest Queen Bee logs in {@code dir} (never {@code keepName}) while the logs total more than
     * {@code capBytes} or number more than {@code maxFiles}; {@code tz} is the zone the names were written in. A missing
     * or unreadable folder does nothing.
     */
    public static Result prune(File dir, String keepName, long capBytes, int maxFiles, TimeZone tz) {
        Result r = new Result();
        File[] all = dir == null ? null : dir.listFiles();
        if (all == null) {
            return r;
        }
        List<File> logs = new ArrayList<>();
        long total = 0;
        for (File f : all) {
            if (f.isFile() && isLog(f.getName())) {
                logs.add(f);
                total += f.length();
            }
        }
        File[] sorted = logs.toArray(new File[0]);
        long[] when = new long[sorted.length];
        for (int i = 0; i < sorted.length; i++) {
            HubLogName.Parsed p = HubLogName.parse(sorted[i].getName());
            when[i] = p != null ? HubLogName.epochMs(p, tz) : sorted[i].lastModified();
        }
        Integer[] order = new Integer[sorted.length];
        for (int i = 0; i < order.length; i++) {
            order[i] = i;
        }
        Arrays.sort(order, (a, b) -> when[a] != when[b] ? Long.compare(when[a], when[b])
                : sorted[a].getName().compareTo(sorted[b].getName()));
        int count = sorted.length;
        for (Integer i : order) {
            if (total <= capBytes && count <= maxFiles) {
                break;
            }
            File f = sorted[i];
            if (f.getName().equals(keepName)) {
                continue;
            }
            long len = f.length();
            if (f.delete()) {
                r.deleted++;
                r.bytesDeleted += len;
                total -= len;
                count--;
            } else {
                r.failed++;
            }
        }
        r.filesLeft = count;
        r.bytesLeft = total;
        return r;
    }
}
