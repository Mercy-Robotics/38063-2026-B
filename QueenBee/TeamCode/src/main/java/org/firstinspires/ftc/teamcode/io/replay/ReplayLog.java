package org.firstinspires.ftc.teamcode.io.replay;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.RecordDelta;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;

/**
 * A Queen Bee WPILOG cut into loops for replay (ARCHITECTURE.md 15, M1-PLAN.md 6.1). A loop starts at its
 * {@code /Loop/Index} record; every raw {@code /Inputs/<group>} and {@code /Outputs/<group>} record after it belongs to that
 * loop. A group not written in a loop holds its last value (the input log writes a group only when it changed), so each
 * loop here has every group's bytes. Groups are matched by entry name, so a log stays readable after a group is added.
 * <p>
 * <b>Gaps:</b> the loop indices must run 0, 1, 2, ... (or start anywhere and step by 1). At the first missing index the
 * log is valid only up to the loop before it: {@link #validLoops()} counts those loops and {@link #validity()} says
 * "replay not valid after loop N" (ARCHITECTURE.md 15, TEST-PLAN.md 5.2 {@code ReplayGapTest}). A file without the
 * {@code /Loop/End} record {@code InputLog.stop()} writes (a power cut, a crash) is valid up to the loop before its last.
 * <p>
 * Laptop only (it allocates while parsing); the per-loop accessors return references and allocate nothing.
 */
public final class ReplayLog {
    private final LogSchema schema;
    private final LogMetadata metadata;
    private final int loops;
    private final long[] loopIndex;
    private final byte[][] loopContext;
    private final byte[][][] inputs;
    private final byte[][][] outputs;
    /** Per loop: {@code /Shot/Solution} and {@code /Shot/Fire} as of that loop (null when never written). */
    private final byte[][][] shots;
    private final double[][] truth;
    private final int validLoops;
    private final String validity;
    private final boolean truncated;

    public ReplayLog(WpilogReader.Log log, LogSchema schema) {
        this.schema = schema;
        this.metadata = LogMetadata.parse(log.extraHeader);
        this.truncated = log.truncated;
        int ni = schema.inputGroups();
        int no = schema.outputGroups();

        // Which schema group each entry id feeds (by name).
        int maxId = 0;
        for (WpilogReader.Entry e : log.entries) {
            maxId = Math.max(maxId, e.id);
        }
        int[] inputOf = new int[maxId + 1];
        int[] outputOf = new int[maxId + 1];
        int[] role = new int[maxId + 1]; // 1 index, 2 loop context, 3 input, 4 output, 5 truth, 6 end, 7 and 8 shot
        for (WpilogReader.Entry e : log.entries) {
            inputOf[e.id] = -1;
            outputOf[e.id] = -1;
            if (e.name.equals(LogSchema.LOOP_INDEX)) {
                role[e.id] = 1;
            } else if (e.name.equals(LogSchema.LOOP_CONTEXT)) {
                role[e.id] = 2;
            } else if (e.name.equals(LogSchema.FIELD_TRUTH)) {
                role[e.id] = 5;
            } else if (e.name.equals(LogSchema.LOOP_END)) {
                role[e.id] = 6;
            } else if (e.name.equals(LogSchema.SHOT_SOLUTION)) {
                role[e.id] = 7;
            } else if (e.name.equals(LogSchema.SHOT_FIRE)) {
                role[e.id] = 8;
            } else {
                for (int g = 0; g < ni; g++) {
                    if (e.name.equals(schema.inputEntryName(g))) {
                        inputOf[e.id] = g;
                        role[e.id] = 3;
                    }
                }
                for (int g = 0; g < no; g++) {
                    if (e.name.equals(schema.outputEntryName(g))) {
                        outputOf[e.id] = g;
                        role[e.id] = 4;
                    }
                }
            }
        }

        List<Long> idx = new ArrayList<>();
        List<byte[]> ctx = new ArrayList<>();
        List<byte[][]> in = new ArrayList<>();
        List<byte[][]> out = new ArrayList<>();
        List<byte[][]> sh = new ArrayList<>();
        List<double[]> tr = new ArrayList<>();
        byte[][] curIn = new byte[ni][];
        byte[][] curOut = new byte[no][];
        byte[][] curShot = new byte[2][];
        boolean open = false;
        boolean ended = false;
        byte[] lastCtx = null;
        for (WpilogReader.Record r : log.records) {
            int id = r.entry.id;
            switch (role[id]) {
                case 1:
                    if (open) {
                        in.set(in.size() - 1, curIn.clone());
                        out.set(out.size() - 1, curOut.clone());
                        sh.set(sh.size() - 1, curShot.clone());
                    }
                    idx.add((long) r.asDouble());
                    ctx.add(null);
                    in.add(null);
                    out.add(null);
                    sh.add(null);
                    tr.add(null);
                    open = true;
                    break;
                case 2:
                    if (open) {
                        lastCtx = decode(lastCtx, r.payload);
                        ctx.set(ctx.size() - 1, lastCtx);
                    }
                    break;
                case 3:
                    if (open) {
                        curIn[inputOf[id]] = decode(curIn[inputOf[id]], r.payload);
                    }
                    break;
                case 4:
                    if (open) {
                        curOut[outputOf[id]] = decode(curOut[outputOf[id]], r.payload);
                    }
                    break;
                case 5:
                    if (open) {
                        tr.set(tr.size() - 1, r.asDoubles());
                    }
                    break;
                case 6:
                    ended = true;
                    break;
                case 7:
                case 8:
                    if (open) {
                        int k = role[id] - 7;
                        curShot[k] = decode(curShot[k], r.payload);
                    }
                    break;
                default:
                    break;
            }
        }
        if (open) {
            in.set(in.size() - 1, curIn.clone());
            out.set(out.size() - 1, curOut.clone());
            sh.set(sh.size() - 1, curShot.clone());
        }
        loops = idx.size();
        loopIndex = new long[loops];
        loopContext = new byte[loops][];
        inputs = new byte[loops][][];
        outputs = new byte[loops][][];
        shots = new byte[loops][][];
        truth = new double[loops][];
        int valid = loops;
        String why = "";
        for (int i = 0; i < loops; i++) {
            loopIndex[i] = idx.get(i);
            loopContext[i] = ctx.get(i);
            inputs[i] = in.get(i);
            outputs[i] = out.get(i);
            shots[i] = sh.get(i);
            truth[i] = tr.get(i);
            if (valid == loops && i > 0 && loopIndex[i] != loopIndex[i - 1] + 1) {
                valid = i;
                why = "replay not valid after loop " + loopIndex[i - 1];
            }
            if (valid == loops && loopContext[i] == null) {
                valid = i;
                why = "replay not valid after loop " + (i == 0 ? -1 : loopIndex[i - 1]) + " (no loop context)";
            }
        }
        if ((truncated || !ended) && why.isEmpty() && loops > 0) {
            // A file without its end record (a power cut, a crash) may end inside a loop: replay stops before it.
            valid = loops - 1;
            why = "replay not valid after loop " + (valid == 0 ? -1 : loopIndex[valid - 1]) + " (file cut off)";
        }
        validLoops = valid;
        validity = why;
    }

    /**
     * One raw payload ({@link RecordDelta}: a full record, or an XOR delta against {@code base}) as the record's bytes. A
     * new array per change, so earlier loops keep theirs. Null when the delta has no base or is malformed.
     */
    static byte[] decode(byte[] base, byte[] payload) {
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

    /** Reads a whole WPILOG file. */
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
        return loops;
    }

    /** Loops before the first gap (all of them in a whole, gap-free log). */
    public int validLoops() {
        return validLoops;
    }

    /** Empty for a whole log, else "replay not valid after loop N". */
    public String validity() {
        return validity;
    }

    public boolean truncated() {
        return truncated;
    }

    public long loopIndex(int i) {
        return loopIndex[i];
    }

    /** The raw {@code LoopContext} record of loop {@code i}. */
    public byte[] loopContext(int i) {
        return loopContext[i];
    }

    /** Input group {@code g}'s record as of loop {@code i} (null if the log never wrote it). */
    public byte[] input(int i, int g) {
        return inputs[i][g];
    }

    /** Output group {@code g}'s record as of loop {@code i} (null if the log never wrote it). */
    public byte[] output(int i, int g) {
        return outputs[i][g];
    }

    /**
     * The shot step's record as of loop {@code i}: {@code k} 0 for {@code /Shot/Solution}, 1 for {@code /Shot/Fire}
     * (null if the log never wrote it).
     */
    public byte[] shot(int i, int k) {
        return shots[i][k];
    }

    /** The sim's true pose {@code [x, y, headingRad]} written in loop {@code i}, or null. */
    public double[] truth(int i) {
        return truth[i];
    }
}
