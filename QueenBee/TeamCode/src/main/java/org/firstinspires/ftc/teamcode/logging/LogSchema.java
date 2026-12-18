package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Every entry of a Queen Bee log, its id, type, and metadata, the group order, and the sizes the ring and the frame
 * buffer are built from (ARCHITECTURE.md 15, KINETIC-PLAN.md 22, M1-PLAN.md 6.1). One explicit table, no reflection:
 * adding an Inputs or Outputs class adds one line to each switch below (and {@code InputsRoundTripTest} checks its
 * fields).
 * <p>
 * <b>Entries.</b> Fixed ids 1 to 15 (13 to 15 free), then the raw input groups from {@link #FIRST_GROUP_ID}, then the
 * raw output groups, then (when the schema has the view, the default) the viewer entries from {@link #FIRST_VIEW_ID}
 * ({@link AScopeView}: four struct schemas, {@code AScope/Field/Robot}, {@code AScope/Field/Shots/Predicted},
 * {@code AScope/Match/Phase}, {@code /DriverStation/Enabled} and {@code /Autonomous}, and in a sim log
 * {@code AScope/Field/Truth}). Readers find entries by name, so the ids may move when a group is added.
 * Names follow KINETIC-PLAN.md 22: {@code "/" + topic}, except {@code Kinetic/Marks}. Raw entries ({@code /Inputs/<group>},
 * {@code /Outputs/<group>}, {@code /Inputs/Loop}) hold one {@link LogRecord} each, compressed by {@link RecordDelta};
 * Kinetic skips the {@code raw} type on import, replay reads it. Readable entries ({@code /Loop/*}, {@code /Field/*},
 * {@code Kinetic/Marks}) use the plain types and Kinetic's metadata.
 * <p>
 * <b>Sizes.</b> {@link #inputGroupMaxBytes} and {@link #outputGroupMaxBytes} come from writing a worst-case Inputs and
 * Outputs ({@link #fillWorstCase}: 16 tags, 16 detections, a full tuning batch, two shovel channels) once at construction.
 * {@link #frameBytes()} bounds one loop; {@link #ringBytes()} holds {@link #RING_SECONDS} of worst-case loops at
 * {@link #DESIGN_LOOP_HZ}; the view adds {@link AScopeView#worstFrameBytes()} to the worst case.
 */
public final class LogSchema {
    /** The marks entry (no leading '/', KINETIC-PLAN.md 22). */
    public static final String MARKS = "Kinetic/Marks";
    public static final String LOOP_INDEX = "/Loop/Index";
    public static final String LOOP_CONTEXT = "/Inputs/Loop";
    public static final String LOOP_DT = "/Loop/DtS";
    public static final String LOOP_DROPPED = "/Loop/Dropped";
    public static final String LOOP_END = "/Loop/End";
    public static final String FIELD_ROBOT = "/Field/Robot";
    public static final String FIELD_TRUTH = "/Field/Truth";
    /** The slow write run this loop: {@code [kind ordinal, device, writes so far]} (only on loops that ran one). */
    public static final String LOOP_SLOW_WRITE = "/Loop/SlowWrite";
    /**
     * A new overrun record (ARCHITECTURE.md 5.7): {@code [loop, periodMs, slowest section ordinal, transactions, hard]},
     * then for a hard overrun up to {@link #OVERRUN_TX_MAX} pairs {@code kind ordinal, device} of that loop's list.
     */
    public static final String LOOP_OVERRUN = "/Loop/Overrun";
    /**
     * The shot step's answer of this loop (M4, SHOT-PHYSICS.md 19): the {@code ShotSolution} record, raw and compressed
     * like a group. Replay recomputes it from the logged inputs; the log copy is for review (Kinetic skips raw entries).
     */
    public static final String SHOT_SOLUTION = "/Shot/Solution";
    /** The fire gate's record of this loop ({@code FireReasons}: blocking reasons, sub-reasons, confidence terms). */
    public static final String SHOT_FIRE = "/Shot/Fire";
    /** Transaction pairs kept in one overrun record. */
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
    /** The first raw group id (inputs, then outputs). */
    public static final int FIRST_GROUP_ID = 16;

    /** Input groups in log order: the 16 IOs, then timing, tuning, worker ({@code Inputs.group} order). */
    private static final String[] INPUT_GROUPS = {
            "Hub", "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer", "Intake", "Shovel", "WallSensor",
            "Limelight", "Webcam", "Led", "Gamepad", "Match", "Timing", "Tuning", "Worker"};

    /** Output groups in log order ({@code Outputs.write} order). */
    private static final String[] OUTPUT_GROUPS = {
            "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer", "Intake", "Shovel", "WallSensor",
            "Limelight", "Webcam", "Led", "Gamepad"};

    /**
     * The first viewer id, right after the raw output groups (docs/SIM-VIEW.md 6): the four struct schemas
     * ({@link WpiStruct#POSE2D_AND_TRANSLATION3D_SCHEMAS}) take this id and the next three.
     */
    public static final int FIRST_VIEW_ID = FIRST_GROUP_ID + INPUT_GROUPS.length + OUTPUT_GROUPS.length;
    public static final int ID_ASCOPE_ROBOT = FIRST_VIEW_ID + WpiStruct.POSE2D_AND_TRANSLATION3D_SCHEMAS;
    public static final int ID_ASCOPE_PREDICTED = ID_ASCOPE_ROBOT + 1;
    public static final int ID_ASCOPE_PHASE = ID_ASCOPE_ROBOT + 2;
    public static final int ID_DS_ENABLED = ID_ASCOPE_ROBOT + 3;
    public static final int ID_DS_AUTONOMOUS = ID_ASCOPE_ROBOT + 4;
    /** Sim logs only. */
    public static final int ID_ASCOPE_TRUTH = ID_ASCOPE_ROBOT + 5;
    /**
     * The autonomy view entries (AUTONOMY.md 14, {@link AScopeView}): started late, in the frame where their source is
     * first set, so a log without them is byte for byte the older form. The three 3D struct schemas (Quaternion,
     * Rotation3d, Pose3d) take this id and the next two.
     */
    public static final int ID_SCHEMA_POSE3D = ID_ASCOPE_TRUTH + 1;
    public static final int ID_ASCOPE_TRACK_ROBOTS = ID_SCHEMA_POSE3D + 3;
    /** Four ids, in {@code world.BallKind} order ({@link AScopeContract#trackBallName}). */
    public static final int ID_ASCOPE_TRACK_BALLS = ID_ASCOPE_TRACK_ROBOTS + 1;
    public static final int ID_ASCOPE_PATH = ID_ASCOPE_TRACK_BALLS + 4;
    public static final int ID_ASCOPE_COMPONENTS = ID_ASCOPE_PATH + 1;

    /** Seconds of worst-case loops the ring holds (ARCHITECTURE.md 15: 1 to 2 s). */
    public static final double RING_SECONDS = 1.5;

    /** The fastest loop rate the ring is sized for [est]: the hub runs about 38 to 54 Hz (ARCHITECTURE.md 5.7). */
    public static final double DESIGN_LOOP_HZ = 60.0;

    /** Bytes of WPILOG framing per record at most: length byte, 1 to 2 id bytes, 2 size bytes, 5 timestamp bytes. */
    public static final int RECORD_OVERHEAD = 10;

    /** Bytes budgeted per mark record (kind, label, data) [est]; a longer frame overflows and is dropped and counted. */
    public static final int MARK_BUDGET = 128;

    private final boolean truth;
    private final boolean view;
    private final int[] inputMax = new int[INPUT_GROUPS.length];
    private final int[] outputMax = new int[OUTPUT_GROUPS.length];
    private final int loopContextBytes;
    private final int shotSolutionBytes;
    private final int shotFireBytes;
    private final int frameBytes;
    private final int worstFrameBytes;

    private LogSchema(boolean truth, boolean view) {
        this.truth = truth;
        this.view = view;
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        fillWorstCase(in, out);
        LogRecord r = new LogRecord();
        int groups = 0;
        for (int g = 0; g < INPUT_GROUPS.length; g++) {
            r.clear();
            writeInput(g, in, r);
            inputMax[g] = r.length();
            groups += RecordDelta.maxEncoded(r.length()) + RECORD_OVERHEAD;
        }
        for (int g = 0; g < OUTPUT_GROUPS.length; g++) {
            r.clear();
            writeOutput(g, out, r);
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
        frameBytes = worstFrameBytes;
    }

    /**
     * The schema of a robot log ({@code ROBOT}) or a sim log ({@code SIM}, which adds {@code /Field/Truth}), with the
     * viewer entries (the committed default of {@code QbTuning.Log.ASCOPE_VIEW}).
     */
    public static LogSchema standard(LogMetadata.World world) {
        return standard(world, true);
    }

    /** As {@link #standard(LogMetadata.World)}; {@code view} false leaves out the viewer entries ({@link AScopeView}). */
    public static LogSchema standard(LogMetadata.World world, boolean view) {
        return new LogSchema(world == LogMetadata.World.SIM, view);
    }

    /** True when the log has the sim's {@code /Field/Truth} entry. */
    public boolean hasTruth() {
        return truth;
    }

    /** True when the log has the viewer entries ({@link AScopeView}, docs/SIM-VIEW.md 6). */
    public boolean hasView() {
        return view;
    }

    // ------------------------------------------------------------------------------------------------ groups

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

    /** The name of input group {@code g} ({@code Hub}, {@code Drive}, ...). */
    public String inputGroupName(int g) {
        return INPUT_GROUPS[g];
    }

    /** The name of output group {@code g}. */
    public String outputGroupName(int g) {
        return OUTPUT_GROUPS[g];
    }

    public String inputEntryName(int g) {
        return "/Inputs/" + INPUT_GROUPS[g];
    }

    public String outputEntryName(int g) {
        return "/Outputs/" + OUTPUT_GROUPS[g];
    }

    /** The index of an input group by name, or -1. */
    public int inputGroupIndex(String name) {
        for (int g = 0; g < INPUT_GROUPS.length; g++) {
            if (INPUT_GROUPS[g].equals(name)) {
                return g;
            }
        }
        return -1;
    }

    /** The index of an output group by name, or -1. */
    public int outputGroupIndex(String name) {
        for (int g = 0; g < OUTPUT_GROUPS.length; g++) {
            if (OUTPUT_GROUPS[g].equals(name)) {
                return g;
            }
        }
        return -1;
    }

    /** The largest record input group {@code g} writes (bytes, before compression). */
    public int inputGroupMaxBytes(int g) {
        return inputMax[g];
    }

    public int outputGroupMaxBytes(int g) {
        return outputMax[g];
    }

    public int loopContextBytes() {
        return loopContextBytes;
    }

    /** The {@code ShotSolution} record's size (bytes, before compression). */
    public int shotSolutionBytes() {
        return shotSolutionBytes;
    }

    /** The {@code FireReasons} record's size (bytes, before compression). */
    public int shotFireBytes() {
        return shotFireBytes;
    }

    /** The frame buffer size: the worst-case loop. */
    public int frameBytes() {
        return frameBytes;
    }

    /** The worst-case loop in bytes (every group in full, every alert edge, a full mark queue). */
    public int worstFrameBytes() {
        return worstFrameBytes;
    }

    /** The ring size: {@link #RING_SECONDS} of worst-case loops at {@link #DESIGN_LOOP_HZ}. */
    public int ringBytes() {
        return (int) Math.ceil(RING_SECONDS * DESIGN_LOOP_HZ * worstFrameBytes);
    }

    /** Writes input group {@code g} of {@code in} (fixed layout). */
    public void writeInput(int g, Inputs in, LogRecord r) {
        switch (g) {
            case 0: in.hub.write(r); break;
            case 1: in.drive.write(r); break;
            case 2: in.odometry.write(r); break;
            case 3: in.imu.write(r); break;
            case 4: in.turret.write(r); break;
            case 5: in.shooter.write(r); break;
            case 6: in.lift.write(r); break;
            case 7: in.indexer.write(r); break;
            case 8: in.intake.write(r); break;
            case 9: in.shovel.write(r); break;
            case 10: in.walls.write(r); break;
            case 11: in.limelight.write(r); break;
            case 12: in.webcam.write(r); break;
            case 13: in.led.write(r); break;
            case 14: in.gamepad.write(r); break;
            case 15: in.match.write(r); break;
            case 16: in.timing.write(r); break;
            case 17: in.tuning.write(r); break;
            case 18: in.worker.write(r); break;
            default: throw new IndexOutOfBoundsException("input group " + g);
        }
    }

    /** Reads input group {@code g} into {@code in}. */
    public void readInput(int g, Inputs in, LogRecord r) {
        switch (g) {
            case 0: in.hub.read(r); break;
            case 1: in.drive.read(r); break;
            case 2: in.odometry.read(r); break;
            case 3: in.imu.read(r); break;
            case 4: in.turret.read(r); break;
            case 5: in.shooter.read(r); break;
            case 6: in.lift.read(r); break;
            case 7: in.indexer.read(r); break;
            case 8: in.intake.read(r); break;
            case 9: in.shovel.read(r); break;
            case 10: in.walls.read(r); break;
            case 11: in.limelight.read(r); break;
            case 12: in.webcam.read(r); break;
            case 13: in.led.read(r); break;
            case 14: in.gamepad.read(r); break;
            case 15: in.match.read(r); break;
            case 16: in.timing.read(r); break;
            case 17: in.tuning.read(r); break;
            case 18: in.worker.read(r); break;
            default: throw new IndexOutOfBoundsException("input group " + g);
        }
    }

    /** Writes output group {@code g} of {@code out} (fixed layout). */
    public void writeOutput(int g, Outputs out, LogRecord r) {
        switch (g) {
            case 0: out.drive.write(r); break;
            case 1: out.odometry.write(r); break;
            case 2: out.imu.write(r); break;
            case 3: out.turret.write(r); break;
            case 4: out.shooter.write(r); break;
            case 5: out.lift.write(r); break;
            case 6: out.indexer.write(r); break;
            case 7: out.intake.write(r); break;
            case 8: out.shovel.write(r); break;
            case 9: out.walls.write(r); break;
            case 10: out.limelight.write(r); break;
            case 11: out.webcam.write(r); break;
            case 12: out.led.write(r); break;
            case 13: out.gamepad.write(r); break;
            default: throw new IndexOutOfBoundsException("output group " + g);
        }
    }

    /** Reads output group {@code g} into {@code out}. */
    public void readOutput(int g, Outputs out, LogRecord r) {
        switch (g) {
            case 0: out.drive.read(r); break;
            case 1: out.odometry.read(r); break;
            case 2: out.imu.read(r); break;
            case 3: out.turret.read(r); break;
            case 4: out.shooter.read(r); break;
            case 5: out.lift.read(r); break;
            case 6: out.indexer.read(r); break;
            case 7: out.intake.read(r); break;
            case 8: out.shovel.read(r); break;
            case 9: out.walls.read(r); break;
            case 10: out.limelight.read(r); break;
            case 11: out.webcam.read(r); break;
            case 12: out.led.read(r); break;
            case 13: out.gamepad.read(r); break;
            default: throw new IndexOutOfBoundsException("output group " + g);
        }
    }

    /**
     * Sets every count-prefixed array to its largest size (16 Limelight tags, 16 webcam detections, a full tuning batch, two
     * shovel channels), so the written records are the worst case (TEST-PLAN.md 4.18 {@code LogSizeTest}).
     */
    public static void fillWorstCase(Inputs in, Outputs out) {
        in.limelight.tagCount = org.firstinspires.ftc.teamcode.io.LimelightInputs.MAX_TAGS;
        in.webcam.count = org.firstinspires.ftc.teamcode.io.WebcamInputs.MAX_DETECTIONS;
        in.tuning.count = org.firstinspires.ftc.teamcode.io.TuningInputs.CAPACITY;
        in.shovel.channels = org.firstinspires.ftc.teamcode.io.ShovelInputs.MAX_CHANNELS;
    }

    // ------------------------------------------------------------------------------------------------ header

    /** An upper bound of the header's bytes (sizes the one INIT allocation). */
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
            // The sim's true pose (ARCHITECTURE.md 19): a pose kind, frame pedro, no role.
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
