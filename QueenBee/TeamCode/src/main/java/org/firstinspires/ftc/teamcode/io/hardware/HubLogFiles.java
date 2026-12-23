package org.firstinspires.ftc.teamcode.io.hardware;

import java.io.File;
import java.io.IOException;
import java.util.TimeZone;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.ByteRing;
import org.firstinspires.ftc.teamcode.logging.HubLogName;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogFolder;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;

/**
 * Opens one OpMode's match log on the hub at INIT ({@link HubLogName} names it from the hub clock and the OpMode kind) and
 * starts its writer thread, which prunes the oldest logs first. File-only: nothing here streams, so competition mode
 * (R704) changes nothing. The wall clock is read here only to name the file.
 */
public final class HubLogFiles {
    /** Writes the Kinetic and AdvantageScope entries (robot pose, predicted arc, match phase) into the match log. */
    public static final boolean ASCOPE_VIEW = true;
    /** Oldest match logs are deleted at INIT past this total. */
    private static final long DISK_CAP_BYTES = 512L * 1024 * 1024;
    /** Oldest match logs are deleted at INIT past this count. */
    private static final int MAX_FILES = 400;
    /** One match log stops growing past this size (LOG_OFF alert). */
    private static final long FILE_CAP_BYTES = 64L * 1024 * 1024;
    /** The match log stops writing when the card has less free space than this (LOG_OFF alert). */
    private static final long MIN_FREE_BYTES = 64L * 1024 * 1024;

    private HubLogFiles() {
    }

    /** An opened log: start the robot with {@link #log} as its recorder; stop it with {@code log.stop()}. */
    public static final class Opened {
        public final InputLog log;
        public final LogWriterThread writer;
        public final File file;

        Opened(InputLog log, LogWriterThread writer, File file) {
            this.log = log;
            this.writer = writer;
            this.file = file;
        }
    }

    /** The most files of one name (the {@code -n} suffix) tried before giving up: no log rather than an overwrite. */
    static final int MAX_SUFFIX = 999;

    /**
     * Opens the log of an OpMode of {@code kind} named {@code opModeName} (its Driver Station name, for the header) and
     * starts its writer thread. Returns null when the folder or the file cannot be made (no SD card means no log, never a
     * crash).
     */
    public static Opened open(MatchInputs.Kind kind, String opModeName) {
        long now = System.currentTimeMillis(); // the file name only
        return open(new File(LogWriterThread.ROBOT_LOG_DIR), now, TimeZone.getDefault(), kind, opModeName,
                RobotLog::ii);
    }

    /** {@link #open(MatchInputs.Kind, String)} in {@code dir} at {@code nowMs} in {@code tz} (tests). */
    static Opened open(File dir, long nowMs, TimeZone tz, MatchInputs.Kind kind, String opModeName,
                       LogWriterThread.TextChannel text) {
        File file = null;
        LogWriterThread.FileSink sink = null;
        try {
            if (!dir.isDirectory() && !dir.mkdirs()) {
                text.line(LogWriterThread.LOG_TAG, "no match log: cannot make " + dir);
                return null;
            }
            file = freeName(dir, nowMs, tz, kind);
            if (file == null) {
                return null;
            }
            LogSchema schema = LogSchema.standard(LogMetadata.World.ROBOT, ASCOPE_VIEW);
            LogMetadata meta = LogMetadata.builder().world(LogMetadata.World.ROBOT).mode(opModeName)
                    .kind(HubLogName.kind(kind)).build();
            ByteRing ring = new ByteRing(schema.ringBytes());
            sink = new LogWriterThread.FileSink(file);
            LogWriterThread writer = new LogWriterThread(ring, sink, text, System::nanoTime,
                    LogWriterThread.DEFAULT_SYNC_PERIOD_S);
            String keep = file.getName();
            writer.housekeeping(() -> LogFolder.prune(dir, keep, DISK_CAP_BYTES, MAX_FILES, tz));
            writer.limit(FILE_CAP_BYTES, dir::getUsableSpace, MIN_FREE_BYTES);
            InputLog log = new InputLog(schema, meta, ring, writer, null);
            log.open();
            writer.start();
            return new Opened(log, writer, file);
        } catch (IOException | RuntimeException e) {
            if (sink != null) {
                try {
                    sink.close();
                } catch (IOException ignored) {
                    // a sink that never wrote: nothing to keep
                }
                file.delete(); // the empty file of a log that never started
            }
            text.line(LogWriterThread.LOG_TAG, "no match log: " + e);
            return null;
        }
    }

    /**
     * The first name of this INIT that no file has ({@code -2}, {@code -3}, ... up to {@link #MAX_SUFFIX}), or null
     * when every one is taken: an existing log is never overwritten.
     */
    static File freeName(File dir, long nowMs, TimeZone tz, MatchInputs.Kind kind) {
        for (int n = 1; n <= MAX_SUFFIX; n++) {
            File f = new File(dir, HubLogName.name(nowMs, tz, kind, n));
            if (!f.exists()) {
                return f;
            }
        }
        return null;
    }
}
