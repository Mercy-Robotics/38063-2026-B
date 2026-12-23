package org.firstinspires.ftc.teamcode.io.replay;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.RecordDelta;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;

/**
 * A WPILOG cut into loops for replay. A loop starts at its {@code /Loop/Index} record. A group not written in a loop holds
 * its last value (the log writes a group only when it changed), so each loop here has every group's bytes. Groups are
 * matched by entry name, so a log stays readable after a group is added.
 * <p>
 * The indices must step by 1. The log is valid only up to the loop before the first missing index; a file with no
 * {@code /Loop/End} record (a power cut, a crash) is valid up to the loop before its last. Laptop only: parsing allocates.
 */
public final class ReplayLog {
    /** One loop's records as of its end; a slot is null until the log writes it. */
    private static final class Loop {
        final long index;
        byte[] context;
        byte[][] slots;
        double[] truth;

        Loop(long index) {
            this.index = index;
        }
    }

    private final LogSchema schema;
    private final LogMetadata metadata;
    private final List<Loop> loops = new ArrayList<>();
    /** Slots are the input groups, then the output groups, then the two shot records. */
    private final int firstOutput;
    private final int firstShot;
    private final int validLoops;
    private final String validity;

    public ReplayLog(WpilogReader.Log log, LogSchema schema) {
        this.schema = schema;
        this.metadata = LogMetadata.parse(log.extraHeader);
        firstOutput = schema.inputGroups();
        firstShot = firstOutput + schema.outputGroups();
        List<String> slotNames = new ArrayList<>();
        for (int g = 0; g < schema.inputGroups(); g++) {
            slotNames.add(schema.inputEntryName(g));
        }
        for (int g = 0; g < schema.outputGroups(); g++) {
            slotNames.add(schema.outputEntryName(g));
        }
        slotNames.add(LogSchema.SHOT_SOLUTION);
        slotNames.add(LogSchema.SHOT_FIRE);

        byte[][] slots = new byte[slotNames.size()][];
        byte[] context = null;
        Loop loop = null;
        boolean ended = false;
        for (WpilogReader.Record r : log.records) {
            String name = r.entry.name;
            if (name.equals(LogSchema.LOOP_END)) {
                ended = true;
            } else if (name.equals(LogSchema.LOOP_INDEX)) {
                if (loop != null) {
                    loop.slots = slots.clone();
                }
                loop = new Loop((long) r.asDouble());
                loops.add(loop);
            } else if (loop == null) {
                continue; // before the first loop
            } else if (name.equals(LogSchema.LOOP_CONTEXT)) {
                context = decode(context, r.payload);
                loop.context = context;
            } else if (name.equals(LogSchema.FIELD_TRUTH)) {
                loop.truth = r.asDoubles();
            } else {
                int k = slotNames.indexOf(name);
                if (k >= 0) {
                    slots[k] = decode(slots[k], r.payload);
                }
            }
        }
        if (loop != null) {
            loop.slots = slots;
        }

        int valid = 0;
        String why = "";
        while (valid < loops.size() && why.isEmpty()) {
            if (valid > 0 && loops.get(valid).index != loops.get(valid - 1).index + 1) {
                why = notValidAfter(valid, "");
            } else if (loops.get(valid).context == null) {
                why = notValidAfter(valid, " (no loop context)");
            } else {
                valid++;
            }
        }
        if ((log.truncated || !ended) && why.isEmpty() && valid > 0) {
            valid--; // the cut may be inside the last loop
            why = notValidAfter(valid, " (file cut off)");
        }
        validLoops = valid;
        validity = why;
    }

    private String notValidAfter(int valid, String reason) {
        return "replay not valid after loop " + (valid == 0 ? -1 : loops.get(valid - 1).index) + reason;
    }

    /**
     * One raw payload ({@link RecordDelta}: a full record, or an XOR delta against {@code base}) as the record's bytes. A
     * new array per change, so earlier loops keep theirs. Null when the delta has no base or is malformed.
     */
    private static byte[] decode(byte[] base, byte[] payload) {
        if (payload.length > 0 && payload[0] == RecordDelta.FULL) {
            byte[] out = new byte[payload.length - 1];
            System.arraycopy(payload, 1, out, 0, out.length);
            return out;
        }
        if (base == null) {
            return null;
        }
        byte[] out = base.clone();
        return RecordDelta.decode(payload, payload.length, out, out.length) < 0 ? null : out;
    }

    public static ReplayLog parse(byte[] wpilog, LogSchema schema) throws WpilogReader.FormatException {
        return new ReplayLog(WpilogReader.read(wpilog), schema);
    }

    public LogSchema schema() {
        return schema;
    }

    public LogMetadata metadata() {
        return metadata;
    }

    /** Loops in the file. */
    public int loops() {
        return loops.size();
    }

    /** Loops before the first gap (all of them in a whole, gap-free log). */
    public int validLoops() {
        return validLoops;
    }

    /** Empty for a whole log, else "replay not valid after loop N". */
    public String validity() {
        return validity;
    }

    public long loopIndex(int i) {
        return loops.get(i).index;
    }

    /** The raw {@code LoopContext} record of loop {@code i}. */
    public byte[] loopContext(int i) {
        return loops.get(i).context;
    }

    /** Input group {@code g}'s record as of loop {@code i} (null if the log never wrote it). */
    public byte[] input(int i, int g) {
        return loops.get(i).slots[g];
    }

    /** Output group {@code g}'s record as of loop {@code i} (null if the log never wrote it). */
    public byte[] output(int i, int g) {
        return loops.get(i).slots[firstOutput + g];
    }

    /**
     * The shot step's record as of loop {@code i}: {@code k} 0 for {@code /Shot/Solution}, 1 for {@code /Shot/Fire}
     * (null if the log never wrote it).
     */
    public byte[] shot(int i, int k) {
        return loops.get(i).slots[firstShot + k];
    }

    /** The sim's true pose {@code [x, y, headingRad]} written in loop {@code i}, or null. */
    public double[] truth(int i) {
        return loops.get(i).truth;
    }
}
