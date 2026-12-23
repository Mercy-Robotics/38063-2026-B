package org.firstinspires.ftc.teamcode.logging;

import java.io.File;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TimeZone;

/**
 * The hub log folder's disk cap: deletes the oldest Queen Bee logs, on the writer thread before its first write
 * ({@link LogWriterThread#housekeeping}). Never the file being written, nor any other file in the folder. Age is the
 * date-time in the name, which copying or touching a file does not change; a name without one uses its modification time.
 * [VERIFY the hub clock: a run named while it was wrong is deleted early.]
 */
public final class LogFolder {
    private LogFolder() {
    }

    /** What one prune did; the {@code Left} counts include the kept file. */
    public static final class Result {
        public int deleted;
        public long bytesDeleted;
        public int filesLeft;
        public long bytesLeft;
    }

    public static boolean isLog(String name) {
        return name.startsWith(HubLogName.PREFIX) && name.endsWith(HubLogName.EXT);
    }

    /**
     * Deletes the oldest logs in {@code dir} (never {@code keepName}) while they total more than {@code capBytes} or number
     * more than {@code maxFiles}; {@code tz} is the zone the names were written in.
     */
    public static Result prune(File dir, String keepName, long capBytes, int maxFiles, TimeZone tz) {
        Result r = new Result();
        File[] all = dir == null ? null : dir.listFiles();
        if (all == null) {
            return r;
        }
        Map<File, Long> writtenMs = new LinkedHashMap<>();
        for (File f : all) {
            if (f.isFile() && isLog(f.getName())) {
                HubLogName.Parsed p = HubLogName.parse(f.getName());
                writtenMs.put(f, p != null ? HubLogName.epochMs(p, tz) : f.lastModified());
                r.bytesLeft += f.length();
            }
        }
        r.filesLeft = writtenMs.size();
        List<File> oldestFirst = new ArrayList<>(writtenMs.keySet());
        oldestFirst.sort(Comparator.comparing((File f) -> writtenMs.get(f)).thenComparing(File::getName));
        for (File f : oldestFirst) {
            if (r.bytesLeft <= capBytes && r.filesLeft <= maxFiles) {
                break;
            }
            long bytes = f.length();
            if (!f.getName().equals(keepName) && f.delete()) {
                r.deleted++;
                r.bytesDeleted += bytes;
                r.filesLeft--;
                r.bytesLeft -= bytes;
            }
        }
        return r;
    }
}
