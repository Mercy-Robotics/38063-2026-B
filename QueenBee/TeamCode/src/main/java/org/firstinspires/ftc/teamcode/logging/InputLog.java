package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * The input log (ARCHITECTURE.md 15, M1-PLAN.md 6.1): {@code Robot} calls it at step 4 with every input and at step 14
 * with every output. It encodes one WPILOG <em>frame</em> per loop into a fixed buffer on the OpMode thread and copies the
 * whole frame into the preallocated {@link ByteRing}; {@link LogWriterThread} does the file I/O. No allocation per loop.
 * <p>
 * <b>Frame layout</b> (one per loop, all records at the loop's timestamp, {@link LogSchema} names the entries):
 * <ol>
 *   <li>{@code /Loop/Index}: the loop index, first, so every record of the frame carries its loop through the frame;</li>
 *   <li>{@code Inputs/Loop}: the raw {@link LoopContext} (the clock reading the replay clock returns);</li>
 *   <li>one raw {@code Inputs/<group>} record per input group, then one raw {@code Outputs/<group>} per output group,
 *       each the group's fixed-layout {@link LogRecord}, written only when its bytes changed since the last written
 *       frame (replay holds the last value, so this is lossless), and always in a key frame (the first frame, every
 *       {@link #KEY_FRAME_EVERY} loops, and the first frame after a drop); outside a key frame each is compressed
 *       against the group's last written record ({@link RecordDelta}, XOR and zero runs, bit exact);</li>
 *   <li>readable entries for people and Kinetic: {@code /Loop/DtS}, {@code /Loop/SlowWrite} on a loop that ran a slow
 *       write, {@code /Loop/Overrun} when the loop timer made a new overrun record, {@code /Field/Robot} when a pose
 *       was given, {@code /Field/Truth} in the sim, {@code /Loop/Dropped} after a drop, and {@code Kinetic/Marks}
 *       records (alert edges as {@code diag}, plus queued marks);</li>
 *   <li>the viewer entries when the schema has them ({@link AScopeView}, docs/SIM-VIEW.md 6: {@code AScope/Field/Robot}
 *       beside {@code /Field/Robot}, the predicted arc at 10 Hz, {@code AScope/Match/Phase} and the two
 *       {@code /DriverStation/*} booleans on change), so Kinetic and AdvantageScope play a hub log as written.</li>
 * </ol>
 * <b>Never stalls the loop:</b> a frame that does not fit in the ring (an SD stall) is dropped whole and counted, so its
 * loop index is missing from the file and replay stops there ("replay not valid after loop N"). A frame larger than the
 * frame buffer is dropped and counted the same way. When the writer thread reports a failed write, the log turns off for
 * the rest of the OpMode with one {@code LOG_OFF} alert; the loop is unaffected ({@code SdFullTest}).
 */
public final class InputLog implements InputRecorder {
    /** A key frame (every group written) at least this often [est]: bounds what a cut file or a slice loses. */
    public static final int KEY_FRAME_EVERY = 50;

    /** Marks queued per loop at most (more are dropped and counted). */
    public static final int MARK_QUEUE = 16;

    /** The alert raised once when the log turns off. */
    public static final String ALERT_LOG_OFF = "LOG_OFF";

    /** The alert raised (edge) while frames are being dropped. */
    public static final String ALERT_LOG_DROP = "LOG_DROP";

    private static final String EDGE_RAISE = "{\"edge\":\"raise\"}";
    private static final String EDGE_CLEAR = "{\"edge\":\"clear\"}";

    private final LogSchema schema;
    private final LogMetadata meta;
    private final ByteRing ring;
    private final LogWriterThread writer;
    private Alerts alerts;
    private int alertOff = -1;
    private int alertDrop = -1;
    private PoseSource poseSource;
    private PoseSource truthSource;

    private final WpilogWriter frame;
    /** The viewer entries (null when the schema has none). */
    private final AScopeView view;
    private final LogRecord rec = new LogRecord();
    private final byte[][] prevIn;
    private final int[] prevInLen;
    private final byte[][] prevOut;
    private final int[] prevOutLen;
    private final byte[][] prevCtx;
    private final int[] prevCtxLen = {-1};
    /** The shot step's two records ({@code /Shot/Solution}, {@code /Shot/Fire}), compressed like a group. */
    private final byte[][] prevShot;
    private final int[] prevShotLen = {-1, -1};
    private final byte[] enc;

    private final String[] markKind = new String[MARK_QUEUE];
    private final String[] markLabel = new String[MARK_QUEUE];
    private final String[] markData = new String[MARK_QUEUE];
    private int marks;

    private boolean opened;
    private boolean ended;
    private boolean off;
    private boolean frameOpen;
    private boolean forceKey = true;
    private long baseNs;
    private boolean baseSet;
    private long frameUs;
    private long frameLoop;
    private long loopsSinceKey;
    private long lastAlertEvent;

    private boolean poseSet;
    private double poseX;
    private double poseY;
    private double poseH;
    private boolean truthSet;
    private double truthX;
    private double truthY;
    private double truthH;

    private long framesWritten;
    private long framesDropped;
    private long oversize;
    private long marksDropped;
    private long bytesOffered;
    private int lastFrameBytes;
    private int maxFrameBytes;
    private long droppedReported;

    /**
     * @param schema the entries (built once, {@link LogSchema#standard(LogMetadata.World)})
     * @param meta the header
     * @param ring the ring (size it with {@link LogSchema#ringBytes()})
     * @param writer the writer thread draining {@code ring}, read for its failure flag (null: none)
     * @param alerts where {@code LOG_OFF} and {@code LOG_DROP} are raised, and whose edges are logged (null: attach later
     *     with {@link #attachAlerts})
     */
    public InputLog(LogSchema schema, LogMetadata meta, ByteRing ring, LogWriterThread writer, Alerts alerts) {
        this.schema = schema;
        this.meta = meta;
        this.ring = ring;
        this.writer = writer;
        attachAlerts(alerts);
        this.frame = new WpilogWriter(schema.frameBytes(), false);
        this.view = schema.hasView() ? new AScopeView(schema.hasTruth()) : null;
        int ni = schema.inputGroups();
        int no = schema.outputGroups();
        prevIn = new byte[ni][];
        prevInLen = new int[ni];
        for (int g = 0; g < ni; g++) {
            prevIn[g] = new byte[schema.inputGroupMaxBytes(g)];
        }
        prevOut = new byte[no][];
        prevOutLen = new int[no];
        int largest = schema.loopContextBytes();
        for (int g = 0; g < no; g++) {
            prevOut[g] = new byte[schema.outputGroupMaxBytes(g)];
            prevOutLen[g] = -1;
            largest = Math.max(largest, schema.outputGroupMaxBytes(g));
        }
        for (int g = 0; g < ni; g++) {
            prevInLen[g] = -1;
            largest = Math.max(largest, schema.inputGroupMaxBytes(g));
        }
        prevCtx = new byte[][] {new byte[schema.loopContextBytes()]};
        prevShot = new byte[][] {new byte[schema.shotSolutionBytes()], new byte[schema.shotFireBytes()]};
        largest = Math.max(largest, Math.max(schema.shotSolutionBytes(), schema.shotFireBytes()));
        enc = new byte[RecordDelta.maxEncoded(largest)];
    }

    /**
     * Uses {@code a} for {@code LOG_OFF} and {@code LOG_DROP} and logs its edges as {@code diag} marks (INIT only; the
     * first non-null call wins). {@code Robot} builds its own {@code Alerts} after its hooks, so the wiring attaches them
     * here once the robot exists.
     */
    public void attachAlerts(Alerts a) {
        if (a == null || alerts != null) {
            return;
        }
        alerts = a;
        alertOff = a.register(ALERT_LOG_OFF, Alerts.Level.WARNING);
        alertDrop = a.register(ALERT_LOG_DROP, Alerts.Level.INFO);
        lastAlertEvent = a.eventTotal();
    }

    /** Reads {@code /Field/Robot} from {@code s} at the end of every loop (INIT; null: none). */
    public void setPoseSource(PoseSource s) {
        poseSource = s;
    }

    /** Reads {@code /Field/Truth} from {@code s} at the end of every loop (sim only; robot code never reads it). */
    public void setTruthSource(PoseSource s) {
        truthSource = s;
    }

    /**
     * Reads {@code AScope/Field/Shots/Predicted} from the shot solver's arc {@code a} at the end of every loop (INIT;
     * null: none). Ignored when the schema has no viewer entries.
     */
    public void setPredictedArc(ShotArc a) {
        if (view != null) {
            view.setArc(a);
        }
    }

    /** The viewer entries' writer (null when the schema has none); tests read its phase. */
    public AScopeView view() {
        return view;
    }

    /**
     * Writes the file header and every entry's Start record into the ring (INIT; allocates the header bytes once).
     * Returns false when the ring cannot hold the header (the log is then off).
     */
    public boolean open() {
        if (opened) {
            return !off;
        }
        opened = true;
        WpilogWriter head = new WpilogWriter(schema.headerBytes(meta), true);
        schema.writeHeader(head, meta);
        if (!ring.offer(head.buffer(), 0, head.size())) {
            turnOff();
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------------------------------------------ InputRecorder

    @Override
    public void recordInputs(LoopContext ctx, Inputs in) {
        if (frameOpen) {
            commit(); // the last loop never reached step 14: keep what it had
        }
        if (!opened) {
            open();
        }
        checkWriter();
        if (off || ended) {
            return;
        }
        if (!baseSet) {
            baseNs = ctx.nowNs;
            baseSet = true;
        }
        frameLoop = ctx.loopIndex;
        frameUs = (ctx.nowNs - baseNs) / 1000L;
        if (frameUs < 0) {
            frameUs = 0;
        }
        boolean key = forceKey || loopsSinceKey >= KEY_FRAME_EVERY;
        if (key) {
            loopsSinceKey = 0;
            forceKey = false;
        }
        loopsSinceKey++;
        frame.clear();
        frameOpen = true;
        frame.appendDouble(LogSchema.ID_LOOP_INDEX, frameUs, ctx.loopIndex);
        rec.clear();
        ctx.write(rec);
        emit(LogSchema.ID_LOOP_CONTEXT, prevCtx, prevCtxLen, 0, key, true);
        for (int g = 0; g < schema.inputGroups(); g++) {
            rec.clear();
            schema.writeInput(g, in, rec);
            emit(schema.inputEntryId(g), prevIn, prevInLen, g, key, false);
        }
        frame.appendDouble(LogSchema.ID_LOOP_DT, frameUs, ctx.dtS);
        if (view != null) {
            view.match(in.match, frameUs);
            if (view.flowerOpens()) {
                mark(AScopeContract.MARK_KIND, AScopeContract.FLOWER_LABEL, AScopeContract.FLOWER_DATA); // 1:00 left
            }
        }
        if (key) {
            outputKey = true;
        }
    }

    private boolean outputKey;
    private final double[] slowBuf = new double[3];
    private final double[] overrunBuf = new double[5 + 2 * LogSchema.OVERRUN_TX_MAX];
    private long lastOverrunLoop = -1;

    @Override
    public void recordDiagnostics(LoopTimer timer, SlowWriteQueue slowWrites) {
        if (off || !frameOpen) {
            return;
        }
        if (slowWrites != null && slowWrites.ranThisLoop() && slowWrites.lastKind() != null) {
            slowBuf[0] = slowWrites.lastKind().ordinal();
            slowBuf[1] = slowWrites.lastDevice();
            slowBuf[2] = slowWrites.written();
            frame.appendDoubles(LogSchema.ID_LOOP_SLOW_WRITE, frameUs, slowBuf, 3);
        }
        if (timer != null && timer.overrunLoop() >= 0 && timer.overrunLoop() != lastOverrunLoop) {
            lastOverrunLoop = timer.overrunLoop();
            boolean hard = timer.overrunPeriodNs() > LoopTimer.HARD_OVERRUN_NS;
            overrunBuf[0] = lastOverrunLoop;
            overrunBuf[1] = timer.overrunPeriodNs() / 1e6;
            overrunBuf[2] = timer.overrunSlowest().ordinal();
            overrunBuf[3] = timer.overrunTxTotal();
            overrunBuf[4] = hard ? 1 : 0;
            int n = 5;
            if (hard) {
                int pairs = Math.min(timer.overrunTxCount(), LogSchema.OVERRUN_TX_MAX);
                for (int i = 0; i < pairs; i++) {
                    overrunBuf[n++] = timer.overrunTxKind(i).ordinal();
                    overrunBuf[n++] = timer.overrunTxDevice(i);
                }
            }
            frame.appendDoubles(LogSchema.ID_LOOP_OVERRUN, frameUs, overrunBuf, n);
        }
    }

    @Override
    public void recordOutputs(LoopContext ctx, Outputs out) {
        if (off || !frameOpen) {
            return;
        }
        boolean key = outputKey;
        outputKey = false;
        for (int g = 0; g < schema.outputGroups(); g++) {
            rec.clear();
            schema.writeOutput(g, out, rec);
            emit(schema.outputEntryId(g), prevOut, prevOutLen, g, key, false);
        }
        commit();
    }

    /**
     * Step 14, before {@link #recordOutputs}: the shot step's solution and fire-gate record of this loop (M4), each
     * written when it changed (always in a key frame).
     */
    @Override
    public void recordShot(ShotSolution solution, FireReasons fire) {
        if (off || !frameOpen) {
            return;
        }
        boolean key = outputKey;
        rec.clear();
        solution.write(rec);
        emit(LogSchema.ID_SHOT_SOLUTION, prevShot, prevShotLen, 0, key, false);
        rec.clear();
        fire.write(rec);
        emit(LogSchema.ID_SHOT_FIRE, prevShot, prevShotLen, 1, key, false);
    }

    // ------------------------------------------------------------------------------------------------ extras

    /** Queues a QB-AUTO line on the writer thread's text channel (dropped and counted there when full; none without one). */
    @Override
    public void qbAuto(String line) {
        if (writer != null) {
            writer.qbAuto(line);
        }
    }

    /** The fused field pose of this loop (meters, radians, Pedro frame), written as {@code /Field/Robot}. */
    public void recordPose(double xM, double yM, double headingRad) {
        poseSet = true;
        poseX = xM;
        poseY = yM;
        poseH = headingRad;
    }

    /** The sim's true pose of this loop, written as {@code /Field/Truth} (sim logs only; robot code never reads it). */
    public void recordTruth(double xM, double yM, double headingRad) {
        truthSet = true;
        truthX = xM;
        truthY = yM;
        truthH = headingRad;
    }

    /**
     * Queues a {@code Kinetic/Marks} record for this loop: {@code kind} one of {@code robot}, {@code shot}, {@code diag}
     * (KINETIC-PLAN.md 22), {@code label} the text, {@code dataJson} a JSON object or null. Keeps the references (pass
     * constants on the loop path). Dropped and counted past {@link #MARK_QUEUE} per loop.
     */
    public void mark(String kind, String label, String dataJson) {
        if (marks >= MARK_QUEUE) {
            marksDropped++;
            return;
        }
        markKind[marks] = kind;
        markLabel[marks] = label;
        markData[marks] = dataJson;
        marks++;
    }

    /** Ends the log: the writer drains, syncs once more, and closes (call from the OpMode's stop). */
    public void stop() {
        if (frameOpen) {
            commit();
        }
        if (!off && opened && !ended) {
            ended = true;
            frame.clear();
            frame.appendBoolean(LogSchema.ID_LOOP_END, frameUs, true);
            if (!ring.offer(frame.buffer(), 0, frame.size())) {
                framesDropped++;
            }
        }
        if (writer != null) {
            writer.requestStop();
        }
    }

    // ------------------------------------------------------------------------------------------------ commit

    private void commit() {
        frameOpen = false;
        if (off) {
            clearExtras();
            return;
        }
        if (!poseSet && poseSource != null && poseSource.poseValid()) {
            recordPose(poseSource.poseXM(), poseSource.poseYM(), poseSource.poseHeadingRad());
        }
        if (!truthSet && truthSource != null && truthSource.poseValid()) {
            recordTruth(truthSource.poseXM(), truthSource.poseYM(), truthSource.poseHeadingRad());
        }
        if (poseSet) {
            frame.appendPose(LogSchema.ID_FIELD_ROBOT, frameUs, poseX, poseY, poseH);
        }
        if (truthSet && schema.hasTruth()) {
            frame.appendPose(LogSchema.ID_FIELD_TRUTH, frameUs, truthX, truthY, truthH);
        }
        if (view != null) {
            view.write(frame, frameUs, poseSet, poseX, poseY, poseH, truthSet && schema.hasTruth(), truthX, truthY,
                    truthH);
        }
        if (framesDropped != droppedReported) {
            frame.appendDouble(LogSchema.ID_LOOP_DROPPED, frameUs, framesDropped);
        }
        if (alerts != null) {
            long total = alerts.eventTotal();
            long fresh = total - lastAlertEvent;
            int held = alerts.eventCount();
            int first = (int) Math.max(0, held - fresh);
            for (int i = first; i < held; i++) {
                int id = alerts.eventId(i);
                frame.appendMark(LogSchema.ID_MARKS, frameUs, "diag", alerts.name(id),
                        alerts.eventRaised(i) ? EDGE_RAISE : EDGE_CLEAR);
            }
            lastAlertEvent = total;
        }
        for (int i = 0; i < marks; i++) {
            frame.appendMark(LogSchema.ID_MARKS, frameUs, markKind[i], markLabel[i], markData[i]);
        }
        clearExtras();
        int n = frame.size();
        if (frame.overflowed()) {
            oversize++;
            drop();
            return;
        }
        if (!ring.offer(frame.buffer(), 0, n)) {
            drop();
            return;
        }
        if (droppedReported != framesDropped) {
            droppedReported = framesDropped;
            if (alerts != null) {
                alerts.clear(alertDrop);
            }
        }
        framesWritten++;
        bytesOffered += n;
        lastFrameBytes = n;
        if (n > maxFrameBytes) {
            maxFrameBytes = n;
        }
    }

    private void drop() {
        framesDropped++;
        forceKey = true; // the next written frame carries every group again
        if (view != null) {
            view.resend(); // and the viewer's on-change values
        }
        if (alerts != null) {
            alerts.raise(alertDrop);
        }
    }

    private void clearExtras() {
        poseSet = false;
        truthSet = false;
        for (int i = 0; i < marks; i++) {
            markKind[i] = null;
            markLabel[i] = null;
            markData[i] = null;
        }
        marks = 0;
    }

    private void checkWriter() {
        if (!off && writer != null && writer.failed()) {
            turnOff();
        }
    }

    private void turnOff() {
        off = true;
        frameOpen = false;
        clearExtras();
        if (alerts != null) {
            alerts.raise(alertOff, writer != null && writer.failed() ? writer.failure() : "log ring too small");
        }
    }

    /**
     * Writes {@code rec} as entry {@code id} when it changed since the group's last written record (always when
     * {@code always} or in a key frame), compressed against that record ({@link RecordDelta}), and keeps it as the new base.
     */
    private void emit(int id, byte[][] prev, int[] lens, int g, boolean key, boolean always) {
        if (rec.overflowed()) {
            oversize++;
            return;
        }
        int n = rec.length();
        byte[] b = rec.bytes();
        if (!always && !key && n == lens[g] && same(b, prev[g], n)) {
            return;
        }
        if (enc.length < RecordDelta.maxEncoded(n)) {
            oversize++;
            lens[g] = -1;
            return;
        }
        int m = RecordDelta.encode(b, n, prev[g], lens[g], key, enc, 0);
        frame.appendRaw(id, frameUs, enc, 0, m);
        copyPrev(prev, lens, g, b, n);
    }

    private static boolean same(byte[] a, byte[] b, int n) {
        for (int i = 0; i < n; i++) {
            if (a[i] != b[i]) {
                return false;
            }
        }
        return true;
    }

    private static void copyPrev(byte[][] prev, int[] lens, int g, byte[] src, int n) {
        if (n > prev[g].length) {
            lens[g] = -1; // larger than the schema said: never equal, always written
            return;
        }
        System.arraycopy(src, 0, prev[g], 0, n);
        lens[g] = n;
    }

    // ------------------------------------------------------------------------------------------------ counters

    /** True once the log turned off (a failed write, or a ring too small for the header). */
    public boolean isOff() {
        return off;
    }

    public long framesWritten() {
        return framesWritten;
    }

    /** Frames dropped whole (ring full or frame too large): each is a missing loop index in the file. */
    public long framesDropped() {
        return framesDropped;
    }

    /** Records or frames larger than their buffer. */
    public long oversize() {
        return oversize;
    }

    public long marksDropped() {
        return marksDropped;
    }

    public long bytesOffered() {
        return bytesOffered;
    }

    /** Bytes of the last frame written. */
    public int lastFrameBytes() {
        return lastFrameBytes;
    }

    public int maxFrameBytes() {
        return maxFrameBytes;
    }

    /** The loop index of the frame being built or last built. */
    public long frameLoop() {
        return frameLoop;
    }
}
