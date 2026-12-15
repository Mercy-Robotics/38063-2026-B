package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;

import java.util.HashSet;
import java.util.Set;

/**
 * Adds the AdvantageScope robot poses to a WPILOG that has only Kinetic's {@code double[3]} poses: a robot's input log,
 * a replay's output, or an older sim log (SIM-3D-DESIGN 3.4, 7 "fallback replay"). Every entry and record is copied
 * as is; then each {@code /Field/Robot} record (x, y m, heading rad, frame P) gets an {@code AScope/Robot}
 * {@code struct:Pose2d} record at the same time, and each {@code /Field/Truth} record an {@code AScope/Truth} one, in
 * frame A ({@link AScopeFrame}). A real-robot log has no truth, so its belief is the robot (belief-main, D3).
 * <p>
 * Each struct schema the poses need is added unless the log already has it. A finished entry is finished again at the
 * same time. An entry's metadata is written once, at its start, with its latest value (what AdvantageScope shows). A log
 * that reuses an entry id is refused; records the reader cannot use (a payload that does not fit its type, a record for
 * an entry that is not open) are left out and counted in {@link Result#badRecords}.
 */
public final class AScopeLogConvert {
    private AScopeLogConvert() {
    }

    /** The converted log and what could not be copied. */
    public static final class Result {
        public final byte[] bytes;
        /** Input records the reader could not use; they are not in {@link #bytes}. */
        public final int badRecords;
        /** True when the input ends inside a record (the cut-off tail is not copied). */
        public final boolean truncated;

        Result(byte[] bytes, int badRecords, boolean truncated) {
            this.bytes = bytes;
            this.badRecords = badRecords;
            this.truncated = truncated;
        }
    }

    /** The converted log's bytes. */
    public static byte[] convert(byte[] wpilog, AScopeFrame frame) throws WpilogReader.FormatException {
        return run(wpilog, frame).bytes;
    }

    /** The converted log, with the count of input records left out. */
    public static Result run(byte[] wpilog, AScopeFrame frame) throws WpilogReader.FormatException {
        WpilogReader.Log log = WpilogReader.read(wpilog);
        Set<Integer> ids = new HashSet<>();
        for (WpilogReader.Entry e : log.entries) {
            if (!ids.add(e.id)) {
                throw new WpilogReader.FormatException("entry id " + e.id + " is used by more than one entry ("
                        + e.name + "); the converter does not copy reused ids");
            }
        }
        WpilogWriter w = WpilogWriter.growable();
        w.header(log.extraHeader == null ? "" : log.extraHeader);
        int maxId = 0;
        WpilogReader.Entry robot = null;
        WpilogReader.Entry truth = null;
        Set<String> schemas = new HashSet<>();
        for (WpilogReader.Entry e : log.entries) {
            w.start(e.id, e.name, e.type, e.metadata == null ? "" : e.metadata, e.startUs);
            maxId = Math.max(maxId, e.id);
            if (stripSlash(e.name).equals("Field/Robot") && WpilogWriter.TYPE_DOUBLE_ARRAY.equals(e.type)) {
                robot = e;
            } else if (stripSlash(e.name).equals("Field/Truth") && WpilogWriter.TYPE_DOUBLE_ARRAY.equals(e.type)) {
                truth = e;
            } else if (e.name.startsWith(WpiStruct.SCHEMA_PREFIX) && !e.records.isEmpty()) {
                schemas.add(e.name.substring(WpiStruct.SCHEMA_PREFIX.length()));
            }
        }
        if (log.entry(SimRecorder.ASCOPE_ROBOT) != null) {
            robot = null; // already converted (a sim view log)
        }
        if (log.entry(SimRecorder.ASCOPE_TRUTH) != null) {
            truth = null;
        }
        int next = maxId + 1;
        for (String name : WpiStruct.NAMES) {
            if (!schemas.contains(name)) {
                w.start(next, WpiStruct.SCHEMA_PREFIX + name, WpiStruct.TYPE_SCHEMA, "", 0);
                w.appendString(next, 0, WpiStruct.schema(name));
                next++;
            }
        }
        int idRobot = -1;
        int idTruth = -1;
        if (robot != null) {
            idRobot = next++;
            w.start(idRobot, SimRecorder.ASCOPE_ROBOT, WpiStruct.POSE2D, "", 0);
        }
        if (truth != null) {
            idTruth = next++;
            w.start(idTruth, SimRecorder.ASCOPE_TRUTH, WpiStruct.POSE2D, "", 0);
        }
        byte[] b = new byte[WpiStruct.POSE2D_BYTES];
        for (WpilogReader.Record r : log.records) {
            w.appendRaw(r.entry.id, r.us, r.payload, 0, r.payload.length);
            int to = r.entry == robot ? idRobot : r.entry == truth ? idTruth : -1;
            if (to >= 0 && r.payload.length >= 24) {
                double[] p = r.asDoubles();
                WpiStruct.putPose2d(b, 0, frame.x(p[0], p[1]), frame.y(p[0], p[1]), AScopeFrame.heading(p[2]));
                w.appendRaw(to, r.us, b, 0, b.length);
            }
        }
        for (WpilogReader.Entry e : log.entries) {
            if (e.finishUs >= 0) {
                w.finish(e.id, e.finishUs);
            }
        }
        return new Result(w.toBytes(), log.badRecords, log.truncated);
    }

    private static String stripSlash(String name) {
        return name.startsWith("/") ? name.substring(1) : name;
    }
}
