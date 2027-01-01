package org.firstinspires.ftc.teamcode.logging;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.TuningInputs;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Every entry of a Queen Bee log: its id, type, metadata, and size. Readers find entries by name, so ids may move when a
 * group is added. Raw entries hold one {@link LogRecord} each, compressed by {@link RecordDelta}, for replay; the others
 * use plain types for people and Kinetic. The view's autonomy entries are started late ({@link AScopeView.Autonomy}).
 */
public final class LogSchema {
    public static final String MARKS = "Kinetic/Marks";
    public static final String LOOP_INDEX = "/Loop/Index";
    public static final String LOOP_CONTEXT = "/Inputs/Loop";
    public static final String LOOP_DT = "/Loop/DtS";
    public static final String LOOP_DROPPED = "/Loop/Dropped";
    public static final String LOOP_END = "/Loop/End";
    public static final String FIELD_ROBOT = "/Field/Robot";
    public static final String FIELD_TRUTH = "/Field/Truth";
    /** {@code [kind ordinal, device, writes so far]}, only on loops that ran a slow write. */
    public static final String LOOP_SLOW_WRITE = "/Loop/SlowWrite";
    /**
     * {@code [loop, periodMs, slowest section ordinal, transactions, hard]}, then for a hard overrun up to
     * {@link #OVERRUN_TX_MAX} pairs {@code kind ordinal, device}.
     */
    public static final String LOOP_OVERRUN = "/Loop/Overrun";
    /** The {@code ShotSolution} record, for review: replay recomputes it. */
    public static final String SHOT_SOLUTION = "/Shot/Solution";
    /** The {@code FireReasons} record. */
    public static final String SHOT_FIRE = "/Shot/Fire";
    public static final int OVERRUN_TX_MAX = 32;

    public static final int ID_LOOP_INDEX = 1;
    public static final int ID_MARKS = 2;
    public static final int ID_LOOP_CONTEXT = 3;
    public static final int ID_LOOP_DT = 4;
    public static final int ID_LOOP_DROPPED = 5;
    public static final int ID_LOOP_END = 6;
    public static final int ID_FIELD_ROBOT = 7;
    public static final int ID_FIELD_TRUTH = 8;
    public static final int ID_LOOP_SLOW_WRITE = 9;
    public static final int ID_LOOP_OVERRUN = 10;
    public static final int ID_SHOT_SOLUTION = 11;
    public static final int ID_SHOT_FIRE = 12;
    /** Raw input groups, then raw output groups. */
    public static final int FIRST_GROUP_ID = 16;

    /** In {@code Inputs.group} order. */
    private static final String[] INPUT_GROUPS = {
            "Hub", "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer", "Intake", "Shovel", "WallSensor",
            "Limelight", "Webcam", "Led", "Gamepad", "Match", "Timing", "Tuning", "Worker",
            "RearWebcam"};

    /** In {@code Outputs.group} order. */
    private static final String[] OUTPUT_GROUPS = {
            "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer", "Intake", "Shovel", "WallSensor",
            "Limelight", "Webcam", "Led", "Gamepad", "RearWebcam"};

    /** The viewer entries, starting with their struct schemas. */
    public static final int FIRST_VIEW_ID = FIRST_GROUP_ID + INPUT_GROUPS.length + OUTPUT_GROUPS.length;
    public static final int ID_ASCOPE_ROBOT = FIRST_VIEW_ID + WpiStruct.POSE2D_AND_TRANSLATION3D_SCHEMAS;
    public static final int ID_ASCOPE_PREDICTED = ID_ASCOPE_ROBOT + 1;
    public static final int ID_ASCOPE_PHASE = ID_ASCOPE_ROBOT + 2;
    public static final int ID_DS_ENABLED = ID_ASCOPE_ROBOT + 3;
    public static final int ID_DS_AUTONOMOUS = ID_ASCOPE_ROBOT + 4;
    /** Sim logs only. */
    public static final int ID_ASCOPE_TRUTH = ID_ASCOPE_ROBOT + 5;
    /** The first id of {@link AScopeView.Autonomy}. */
    public static final int ID_SCHEMA_POSE3D = ID_ASCOPE_TRUTH + 1;

    /** Seconds of worst-case loops the ring holds. */
    public static final double RING_SECONDS = 1.5;

    /** The fastest loop rate the ring is sized for; the hub runs about 38 to 54 Hz. */
    public static final double DESIGN_LOOP_HZ = 60.0;

    /** WPILOG framing per record at most: length byte, 2 id, 2 size, and 5 timestamp bytes. */
    public static final int RECORD_OVERHEAD = 10;

    /** Bytes budgeted per mark record; a longer frame overflows and is dropped and counted. */
    public static final int MARK_BUDGET = 128;

    private final boolean truth;
    private final boolean view;
    private final int[] inputMax = new int[INPUT_GROUPS.length];
    private final int[] outputMax = new int[OUTPUT_GROUPS.length];
    private final int loopContextBytes;
    private final int shotSolutionBytes;
    private final int shotFireBytes;
    private final int worstFrameBytes;

    private LogSchema(boolean truth, boolean view) {
        this.truth = truth;
        this.view = view;
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        fillWorstCase(in);
        LogRecord r = new LogRecord();
        int groups = 0;
        for (int g = 0; g < INPUT_GROUPS.length; g++) {
            r.clear();
            in.group(g).write(r);
            inputMax[g] = r.length();
            groups += RecordDelta.maxEncoded(r.length()) + RECORD_OVERHEAD;
        }
        for (int g = 0; g < OUTPUT_GROUPS.length; g++) {
            r.clear();
            out.group(g).write(r);
            outputMax[g] = r.length();
            groups += RecordDelta.maxEncoded(r.length()) + RECORD_OVERHEAD;
        }
        r.clear();
        new LoopContext().write(r);
        loopContextBytes = r.length();
        r.clear();
        new ShotSolution().write(r);
        shotSolutionBytes = r.length();
        r.clear();
        new FireReasons().write(r);
        shotFireBytes = r.length();
        int fixed = (8 + RECORD_OVERHEAD) // loop index
                + RecordDelta.maxEncoded(loopContextBytes) + RECORD_OVERHEAD
                + (8 + RECORD_OVERHEAD) // dt
                + (8 + RECORD_OVERHEAD) // dropped
                + 2 * (24 + RECORD_OVERHEAD) // robot and truth poses
                + (3 * 8 + RECORD_OVERHEAD) // slow write
                + ((5 + 2 * OVERRUN_TX_MAX) * 8 + RECORD_OVERHEAD) // overrun record
                + RecordDelta.maxEncoded(shotSolutionBytes) + RECORD_OVERHEAD // shot solution
                + RecordDelta.maxEncoded(shotFireBytes) + RECORD_OVERHEAD // fire-gate record
                + (view ? AScopeView.worstFrameBytes() : 0); // the viewer entries
        // Worst case: every group written in full, and every alert edge plus a full mark queue in one loop.
        worstFrameBytes = fixed + groups + (InputLog.MARK_QUEUE + Alerts.EVENT_CAPACITY) * (MARK_BUDGET + RECORD_OVERHEAD);
    }

    /** With the viewer entries; a SIM log also has {@code /Field/Truth}. */
    public static LogSchema standard(LogMetadata.World world) {
        return standard(world, true);
    }

    public static LogSchema standard(LogMetadata.World world, boolean view) {
        return new LogSchema(world == LogMetadata.World.SIM, view);
    }

    public boolean hasTruth() {
        return truth;
    }

    public boolean hasView() {
        return view;
    }

    public int inputGroups() {
        return INPUT_GROUPS.length;
    }

    public int outputGroups() {
        return OUTPUT_GROUPS.length;
    }

    public int inputEntryId(int g) {
        return FIRST_GROUP_ID + g;
    }

    public int outputEntryId(int g) {
        return FIRST_GROUP_ID + INPUT_GROUPS.length + g;
    }

    public String inputGroupName(int g) {
        return INPUT_GROUPS[g];
    }

    public String outputGroupName(int g) {
        return OUTPUT_GROUPS[g];
    }

    public String inputEntryName(int g) {
        return "/Inputs/" + INPUT_GROUPS[g];
    }

    public String outputEntryName(int g) {
        return "/Outputs/" + OUTPUT_GROUPS[g];
    }

    /** -1 when there is no such group. */
    public int inputGroupIndex(String name) {
        return Arrays.asList(INPUT_GROUPS).indexOf(name);
    }

    /** -1 when there is no such group. */
    public int outputGroupIndex(String name) {
        return Arrays.asList(OUTPUT_GROUPS).indexOf(name);
    }

    /** The largest record group {@code g} writes, before compression (as all the sizes below). */
    public int inputGroupMaxBytes(int g) {
        return inputMax[g];
    }

    public int outputGroupMaxBytes(int g) {
        return outputMax[g];
    }

    public int loopContextBytes() {
        return loopContextBytes;
    }

    public int shotSolutionBytes() {
        return shotSolutionBytes;
    }

    public int shotFireBytes() {
        return shotFireBytes;
    }

    /** The worst-case loop in bytes (every group in full, every alert edge, a full mark queue). */
    public int worstFrameBytes() {
        return worstFrameBytes;
    }

    public int ringBytes() {
        return (int) Math.ceil(RING_SECONDS * DESIGN_LOOP_HZ * worstFrameBytes);
    }

    /** Sets every count-prefixed array to its largest size. */
    public static void fillWorstCase(Inputs in) {
        in.limelight.tagCount = LimelightInputs.MAX_TAGS;
        in.webcam.count = WebcamInputs.MAX_DETECTIONS;
        in.rearWebcam.present = true;
        in.rearWebcam.balls.count = WebcamInputs.MAX_DETECTIONS;
        in.tuning.count = TuningInputs.CAPACITY;
        in.shovel.channels = ShovelInputs.MAX_CHANNELS;
    }

    /** An upper bound. */
    public int headerBytes(LogMetadata meta) {
        return 4096 + 4 * WpilogWriter.utf8Length(meta.toJson());
    }

    /** Writes the file header and every Start record. */
    public void writeHeader(WpilogWriter w, LogMetadata meta) {
        w.header(meta.toJson());
        w.start(ID_LOOP_INDEX, LOOP_INDEX, WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(ID_MARKS, MARKS, WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS, 0);
        w.start(ID_LOOP_CONTEXT, LOOP_CONTEXT, WpilogWriter.TYPE_RAW, LogMetadataJson.raw("Loop"), 0);
        w.start(ID_LOOP_DT, LOOP_DT, WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value("loopTime", "Loop", "s"), 0);
        w.start(ID_LOOP_DROPPED, LOOP_DROPPED, WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(ID_LOOP_END, LOOP_END, WpilogWriter.TYPE_BOOLEAN, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(ID_FIELD_ROBOT, FIELD_ROBOT, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        w.start(ID_LOOP_SLOW_WRITE, LOOP_SLOW_WRITE, WpilogWriter.TYPE_DOUBLE_ARRAY,
                LogMetadataJson.value(null, "Loop", null), 0);
        w.start(ID_LOOP_OVERRUN, LOOP_OVERRUN, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(ID_SHOT_SOLUTION, SHOT_SOLUTION, WpilogWriter.TYPE_RAW, LogMetadataJson.raw("Shot"), 0);
        w.start(ID_SHOT_FIRE, SHOT_FIRE, WpilogWriter.TYPE_RAW, LogMetadataJson.raw("Shot"), 0);
        if (truth) {
            w.start(ID_FIELD_TRUTH, FIELD_TRUTH, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        }
        for (int g = 0; g < INPUT_GROUPS.length; g++) {
            w.start(inputEntryId(g), inputEntryName(g), WpilogWriter.TYPE_RAW, LogMetadataJson.raw(INPUT_GROUPS[g]), 0);
        }
        for (int g = 0; g < OUTPUT_GROUPS.length; g++) {
            w.start(outputEntryId(g), outputEntryName(g), WpilogWriter.TYPE_RAW, LogMetadataJson.raw(OUTPUT_GROUPS[g]), 0);
        }
        if (view) {
            AScopeView.writeHeader(w, truth);
        }
    }
}
