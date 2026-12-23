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
 * The input log: one WPILOG frame per loop, holding every input (step 4) and every output (step 14), built in a fixed
 * buffer on the OpMode thread and copied whole into the {@link ByteRing} that {@link LogWriterThread} drains. No
 * allocation per loop.
 * <p>
 * A group record is written only when its bytes changed, compressed against its last written record
 * ({@link RecordDelta}). A key frame writes every group in full: the first frame, every {@link #KEY_FRAME_EVERY} loops,
 * and the first frame after a drop. {@link LogSchema} names the entries.
 * <p>
 * Never stalls the loop: a frame that does not fit is dropped whole and counted, so its loop index is missing and replay
 * stops there. A failed write turns the log off for the rest of the OpMode with one {@code LOG_OFF} alert.
 */
public final class InputLog implements InputRecorder {
    /** Bounds what a cut file or a slice loses. */
    public static final int KEY_FRAME_EVERY = 50;

    /** Marks held per loop; more are dropped. */
    public static final int MARK_QUEUE = 16;

    /** Raised once when the log turns off. */
    public static final String ALERT_LOG_OFF = "LOG_OFF";

    /** Active while frames are being dropped. */
    public static final String ALERT_LOG_DROP = "LOG_DROP";

    private static final String EDGE_RAISE = "{\"edge\":\"raise\"}";
    private static final String EDGE_CLEAR = "{\"edge\":\"clear\"}";

    /** The last written record of one raw entry. */
    private static final class Last {
        final byte[] bytes;
        /** -1 when there is none to compare or compress against. */
        int len = -1;

        Last(int maxBytes) {
            bytes = new byte[maxBytes];
        }

        boolean equalTo(byte[] b, int n) {
            if (n != len) {
                return false;
            }
            for (int i = 0; i < n; i++) {
                if (b[i] != bytes[i]) {
                    return false;
                }
            }
            return true;
        }

        void keep(byte[] b, int n) {
            if (n > bytes.length) {
                len = -1; // larger than the schema said: always written in full
                return;
            }
            System.arraycopy(b, 0, bytes, 0, n);
            len = n;
        }
    }

    /** This loop's pose, given by a call or read from a source at the end of the loop. */
    private static final class LoopPose {
        PoseSource source;
        boolean set;
        double xM;
        double yM;
        double headingRad;

        void set(double x, double y, double heading) {
            set = true;
            xM = x;
            yM = y;
            headingRad = heading;
        }

        void readSource() {
            if (!set && source != null && source.poseValid()) {
                set(source.poseXM(), source.poseYM(), source.poseHeadingRad());
            }
        }
    }

    private final LogSchema schema;
    private final LogMetadata meta;
    private final ByteRing ring;
    private final LogWriterThread writer;
    private Alerts alerts;
    private int alertOff = -1;
    private int alertDrop = -1;
    private long lastAlertEvent;

    private final WpilogWriter frame;
    /** The viewer entries (null when the schema has none). */
    private final AScopeView view;
    private final LogRecord rec = new LogRecord();
    private final byte[] enc;
    private final Last lastContext;
    private final Last[] lastIn;
    private final Last[] lastOut;
    private final Last lastSolution;
    private final Last lastFire;

    private final LoopPose pose = new LoopPose();
    private final LoopPose truth = new LoopPose();
    private final String[] markKind = new String[MARK_QUEUE];
    private final String[] markLabel = new String[MARK_QUEUE];
    private final String[] markData = new String[MARK_QUEUE];
    private int marks;
    private final double[] slowBuf = new double[3];
    private final double[] overrunBuf = new double[5 + 2 * LogSchema.OVERRUN_TX_MAX];
    private long lastOverrunLoop = -1;

    private boolean opened;
    private boolean ended;
    private boolean off;
    private boolean frameOpen;
    private boolean forceKey = true;
    /** The next outputs are written in full (held over when a key frame never reached step 14). */
    private boolean outputKey;
    private long loopsSinceKey;
    private long baseNs;
    private boolean baseSet;
    private long frameUs;

    private long framesWritten;
    private long framesDropped;
    private long droppedReported;
    private int lastFrameBytes;

    /**
     * @param ring size it with {@link LogSchema#ringBytes()}
     * @param writer the thread draining {@code ring} (null: none)
     * @param alerts null: attach later with {@link #attachAlerts}
     */
    public InputLog(LogSchema schema, LogMetadata meta, ByteRing ring, LogWriterThread writer, Alerts alerts) {
        this.schema = schema;
        this.meta = meta;
        this.ring = ring;
        this.writer = writer;
        attachAlerts(alerts);
        frame = new WpilogWriter(schema.worstFrameBytes(), false);
        view = schema.hasView() ? new AScopeView(schema.hasTruth()) : null;
        lastContext = new Last(schema.loopContextBytes());
        lastSolution = new Last(schema.shotSolutionBytes());
        lastFire = new Last(schema.shotFireBytes());
        int largest = Math.max(lastContext.bytes.length, Math.max(lastSolution.bytes.length, lastFire.bytes.length));
        lastIn = new Last[schema.inputGroups()];
        for (int g = 0; g < lastIn.length; g++) {
            lastIn[g] = new Last(schema.inputGroupMaxBytes(g));
            largest = Math.max(largest, lastIn[g].bytes.length);
        }
        lastOut = new Last[schema.outputGroups()];
        for (int g = 0; g < lastOut.length; g++) {
            lastOut[g] = new Last(schema.outputGroupMaxBytes(g));
            largest = Math.max(largest, lastOut[g].bytes.length);
        }
        enc = new byte[RecordDelta.maxEncoded(largest)];
    }

    /**
     * Raises this log's alerts on {@code a} and logs the edges of all its alerts as {@code diag} marks (INIT only; the
     * first non-null call wins).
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

    /** Reads {@code /Field/Robot} from {@code s} at the end of every loop (null: none). */
    public void setPoseSource(PoseSource s) {
        pose.source = s;
    }

    /** Reads {@code /Field/Truth} from {@code s} at the end of every loop (sim only). */
    public void setTruthSource(PoseSource s) {
        truth.source = s;
    }

    /** The shot solver's arc, drawn by the viewer entries (null: none). */
    public void setPredictedArc(ShotArc a) {
        if (view != null) {
            view.setArc(a);
        }
    }

    /** The viewer entries' writer (null when the schema has none). */
    public AScopeView view() {
        return view;
    }

    /** Writes the header into the ring (INIT; allocates). False when it does not fit: the log is then off. */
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

    @Override
    public void recordInputs(LoopContext ctx, Inputs in) {
        if (frameOpen) {
            commit(); // the last loop never reached step 14: keep what it had
        }
        if (!opened) {
            open();
        }
        if (!off && writer != null && writer.failed()) {
            turnOff();
        }
        if (off || ended) {
            return;
        }
        if (!baseSet) {
            baseNs = ctx.nowNs;
            baseSet = true;
        }
        frameUs = Math.max(0, (ctx.nowNs - baseNs) / 1000L);
        boolean key = forceKey || loopsSinceKey >= KEY_FRAME_EVERY;
        if (key) {
            loopsSinceKey = 0;
            forceKey = false;
            outputKey = true;
        }
        loopsSinceKey++;
        frame.clear();
        frameOpen = true;
        frame.appendDouble(LogSchema.ID_LOOP_INDEX, frameUs, ctx.loopIndex);
        rec.clear();
        ctx.write(rec);
        emit(LogSchema.ID_LOOP_CONTEXT, lastContext, key, true);
        for (int g = 0; g < lastIn.length; g++) {
            rec.clear();
            in.group(g).write(rec);
            emit(schema.inputEntryId(g), lastIn[g], key, false);
        }
        frame.appendDouble(LogSchema.ID_LOOP_DT, frameUs, ctx.dtS);
        if (view != null) {
            view.match(in.match, frameUs);
            if (view.flowerOpens()) {
                mark(AScopeContract.MARK_KIND, AScopeContract.FLOWER_LABEL, AScopeContract.FLOWER_DATA);
            }
        }
    }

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
            int pairs = hard ? Math.min(timer.overrunTxCount(), LogSchema.OVERRUN_TX_MAX) : 0;
            for (int i = 0; i < pairs; i++) {
                overrunBuf[n++] = timer.overrunTxKind(i).ordinal();
                overrunBuf[n++] = timer.overrunTxDevice(i);
            }
            frame.appendDoubles(LogSchema.ID_LOOP_OVERRUN, frameUs, overrunBuf, n);
        }
    }

    @Override
    public void recordShot(ShotSolution solution, FireReasons fire) {
        if (off || !frameOpen) {
            return;
        }
        rec.clear();
        solution.write(rec);
        emit(LogSchema.ID_SHOT_SOLUTION, lastSolution, outputKey, false);
        rec.clear();
        fire.write(rec);
        emit(LogSchema.ID_SHOT_FIRE, lastFire, outputKey, false);
    }

    @Override
    public void recordOutputs(LoopContext ctx, Outputs out) {
        if (off || !frameOpen) {
            return;
        }
        for (int g = 0; g < lastOut.length; g++) {
            rec.clear();
            out.group(g).write(rec);
            emit(schema.outputEntryId(g), lastOut[g], outputKey, false);
        }
        outputKey = false;
        commit();
    }

    @Override
    public void qbAuto(String line) {
        if (writer != null) {
            writer.qbAuto(line);
        }
    }

    /** This loop's fused field pose (m, rad, Pedro frame), written as {@code /Field/Robot}. */
    public void recordPose(double xM, double yM, double headingRad) {
        pose.set(xM, yM, headingRad);
    }

    /** This loop's true pose, written as {@code /Field/Truth} (sim logs only). */
    public void recordTruth(double xM, double yM, double headingRad) {
        truth.set(xM, yM, headingRad);
    }

    /**
     * Queues a {@code Kinetic/Marks} record for this loop; {@code dataJson} is a JSON object or null. Keeps the
     * references, so pass constants on the loop path.
     */
    public void mark(String kind, String label, String dataJson) {
        if (marks >= MARK_QUEUE) {
            return;
        }
        markKind[marks] = kind;
        markLabel[marks] = label;
        markData[marks] = dataJson;
        marks++;
    }

    /** Ends the log: the writer drains, syncs once more, and closes (the OpMode's stop). */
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

    private void commit() {
        frameOpen = false;
        if (off) {
            clearExtras();
            return;
        }
        appendPoses();
        if (framesDropped != droppedReported) {
            frame.appendDouble(LogSchema.ID_LOOP_DROPPED, frameUs, framesDropped);
        }
        appendMarks();
        clearExtras();
        if (frame.overflowed() || !ring.offer(frame.buffer(), 0, frame.size())) {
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
        lastFrameBytes = frame.size();
    }

    private void appendPoses() {
        pose.readSource();
        truth.readSource();
        boolean hasTruth = truth.set && schema.hasTruth();
        if (pose.set) {
            frame.appendPose(LogSchema.ID_FIELD_ROBOT, frameUs, pose.xM, pose.yM, pose.headingRad);
        }
        if (hasTruth) {
            frame.appendPose(LogSchema.ID_FIELD_TRUTH, frameUs, truth.xM, truth.yM, truth.headingRad);
        }
        if (view != null) {
            view.write(frame, frameUs, pose.set, pose.xM, pose.yM, pose.headingRad, hasTruth, truth.xM, truth.yM,
                    truth.headingRad);
        }
    }

    private void appendMarks() {
        if (alerts != null) {
            long total = alerts.eventTotal();
            int held = alerts.eventCount();
            for (int i = (int) Math.max(0, held - (total - lastAlertEvent)); i < held; i++) {
                frame.appendMark(LogSchema.ID_MARKS, frameUs, "diag", alerts.name(alerts.eventId(i)),
                        alerts.eventRaised(i) ? EDGE_RAISE : EDGE_CLEAR);
            }
            lastAlertEvent = total;
        }
        for (int i = 0; i < marks; i++) {
            frame.appendMark(LogSchema.ID_MARKS, frameUs, markKind[i], markLabel[i], markData[i]);
        }
    }

    private void drop() {
        framesDropped++;
        forceKey = true; // the next written frame carries every group again
        if (view != null) {
            view.resend();
        }
        if (alerts != null) {
            alerts.raise(alertDrop);
        }
    }

    private void clearExtras() {
        pose.set = false;
        truth.set = false;
        for (int i = 0; i < marks; i++) {
            markKind[i] = null;
            markLabel[i] = null;
            markData[i] = null;
        }
        marks = 0;
    }

    private void turnOff() {
        off = true;
        frameOpen = false;
        clearExtras();
        if (alerts != null) {
            alerts.raise(alertOff, writer != null && writer.failed() ? writer.failure() : "log ring too small");
        }
    }

    /** Writes {@code rec} as entry {@code id} when it changed, when {@code always}, or in a key frame. */
    private void emit(int id, Last last, boolean key, boolean always) {
        if (rec.overflowed()) {
            return;
        }
        int n = rec.length();
        byte[] b = rec.bytes();
        if (!always && !key && last.equalTo(b, n)) {
            return;
        }
        if (enc.length < RecordDelta.maxEncoded(n)) {
            last.len = -1;
            return;
        }
        int m = RecordDelta.encode(b, n, last.bytes, last.len, key, enc, 0);
        frame.appendRaw(id, frameUs, enc, 0, m);
        last.keep(b, n);
    }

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

    public int lastFrameBytes() {
        return lastFrameBytes;
    }
}
