package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.ShotArc;

/**
 * The hub writer (docs/SIM-VIEW.md 6): the viewer-contract entries ({@link AScopeContract}, Kinetic G47) that
 * {@link InputLog} adds to every frame, so Kinetic and AdvantageScope play a real match log with no conversion. Kinetic
 * writes no log on the hub, so the robot's own input log carries them.
 * <p>
 * <b>ADAPTER, remove when Kinetic's {@code KineticView} API (1.10.0) writes these entries on the hub.</b>
 * <p>
 * What the robot knows, and so writes (meters and radians, FTC center frame, {@link AScopeFrame#manual()}):
 * <ul>
 *   <li>{@code AScope/Field/Robot} ({@code struct:Pose2d}): the pose belief, every frame with a valid pose (the same
 *       moment as {@code /Field/Robot}); with no truth in a robot log, Kinetic draws it as the robot;</li>
 *   <li>{@code AScope/Field/Truth} ({@code struct:Pose2d}): sim input logs only (the schema has truth);</li>
 *   <li>{@code AScope/Field/Shots/Predicted} ({@code struct:Translation3d[]}): the shot solver's arc while it has one,
 *       at most every {@link #ARC_PERIOD_US} (10 Hz), and one empty record when it ends;</li>
 *   <li>{@code AScope/Match/Phase} ({@code string}, on change) from the OpMode kind, its phase, and the time since the
 *       first RUNNING frame: {@code auto} (an AUTO OpMode running), {@code teleop}, then {@code endgame} from
 *       {@link AScopeContract#ENDGAME_LEFT_S} of {@link QbTuning.Match#TELEOP_SEC} left (a TELEOP OpMode running), and
 *       {@code ended} once a phase was written and the OpMode stopped. The robot has no field timer, so it never writes
 *       {@code transition}; PIT and TUNING runs write no phase. At 1:00 left (FLOWER scoring opens,
 *       {@link AScopeContract#FLOWER_OPENS_LEFT_S}) {@link InputLog} queues one {@code Kinetic/Marks} mark instead
 *       ({@link #flowerOpens()});</li>
 *   <li>{@code /DriverStation/Enabled} and {@code /DriverStation/Autonomous} ({@code boolean}), AdvantageScope's
 *       timeline bands, from the phase ({@link AScopeContract#enabled}, {@link AScopeContract#autonomous}): written at
 *       the first frame and on change.</li>
 * </ul>
 * HIVE angles and pieces are not known on the robot, so those entries are absent (Kinetic keeps its staged pieces and
 * the start tilt). After a dropped frame the phase, the booleans, and the arc are written again in the next frame, so a
 * drop never leaves a stale value. Everything is encoded into the frame buffer {@code InputLog} already fills: no
 * allocation, no I/O.
 */
public final class AScopeView {
    /** The predicted arc's period while it is shown (10 Hz, as the sim view). */
    public static final long ARC_PERIOD_US = 100_000L;

    /** The longest phase string ({@code transition}). */
    static final int PHASE_MAX_BYTES = 10;

    private final boolean truth;
    private final AScopeFrame frame = AScopeFrame.manual();
    private final byte[] buf = new byte[ShotArc.POINTS * WpiStruct.TRANSLATION3D_BYTES];
    private ShotArc arc;

    private long runStartUs = -1;
    private double prevLeftS = Double.POSITIVE_INFINITY;
    private boolean flowerOpens;
    private String phase;
    private String lastPhase;
    private boolean lastEnabled;
    private boolean lastAuto;
    private int lastArcN;
    private long lastArcUs;
    private boolean resend = true;

    /** @param truth true for a sim log (writes {@code AScope/Field/Truth}) */
    public AScopeView(boolean truth) {
        this.truth = truth;
    }

    /** The solver's arc read at the end of every loop (INIT; null: no arc entry records). */
    public void setArc(ShotArc a) {
        arc = a;
    }

    /** The bytes one frame adds at most: both poses, a full arc, the longest phase, and both booleans. */
    public static int worstFrameBytes() {
        int r = LogSchema.RECORD_OVERHEAD;
        return 2 * (WpiStruct.POSE2D_BYTES + r) + ShotArc.POINTS * WpiStruct.TRANSLATION3D_BYTES + r
                + PHASE_MAX_BYTES + r + 2 * (1 + r);
    }

    /** Starts the four struct schemas and the view entries (ids from {@link LogSchema#FIRST_VIEW_ID}). */
    static void writeHeader(WpilogWriter w, boolean truth) {
        WpiStruct.writeSchemas(w, LogSchema.FIRST_VIEW_ID, WpiStruct.POSE2D_AND_TRANSLATION3D_SCHEMAS);
        w.start(LogSchema.ID_ASCOPE_ROBOT, AScopeContract.ROBOT, WpiStruct.POSE2D, AScopeContract.META_ROBOT, 0);
        w.start(LogSchema.ID_ASCOPE_PREDICTED, AScopeContract.PREDICTED_ARC, WpiStruct.TRANSLATION3D_ARRAY,
                AScopeContract.META_SHOT, 0);
        w.start(LogSchema.ID_ASCOPE_PHASE, AScopeContract.PHASE, WpilogWriter.TYPE_STRING, AScopeContract.META_PHASE, 0);
        w.start(LogSchema.ID_DS_ENABLED, AScopeContract.DS_ENABLED, WpilogWriter.TYPE_BOOLEAN, AScopeContract.META_DS, 0);
        w.start(LogSchema.ID_DS_AUTONOMOUS, AScopeContract.DS_AUTONOMOUS, WpilogWriter.TYPE_BOOLEAN,
                AScopeContract.META_DS, 0);
        if (truth) {
            w.start(LogSchema.ID_ASCOPE_TRUTH, AScopeContract.TRUTH, WpiStruct.POSE2D, AScopeContract.META_TRUTH, 0);
        }
    }

    /** Step 4: this loop's match phase from the logged {@link MatchInputs} at log time {@code us}. */
    public void match(MatchInputs m, long us) {
        boolean running = m.phase == MatchInputs.Phase.RUNNING;
        if (running && runStartUs < 0) {
            runStartUs = us;
        }
        double left = QbTuning.Match.TELEOP_SEC;
        if (runStartUs >= 0) {
            left = Math.max(0.0, left - (us - runStartUs) * 1e-6);
        }
        boolean ended = m.phase == MatchInputs.Phase.STOPPED && lastPhase != null;
        boolean teleop = running && m.opModeKind == MatchInputs.Kind.TELEOP;
        phase = AScopeContract.phase(running && m.opModeKind == MatchInputs.Kind.AUTO, false, teleop, left, ended);
        flowerOpens = AScopeContract.flowerOpens(teleop, prevLeftS, left);
        if (teleop) {
            prevLeftS = left;
        }
    }

    /** The phase string of the frame being built (null before the match). */
    public String phase() {
        return phase;
    }

    /**
     * True for the one frame where a running TELEOP reaches {@link AScopeContract#FLOWER_OPENS_LEFT_S} (1:00 left):
     * {@link InputLog} then queues the FLOWER-opens mark (a mark, not a phase).
     */
    public boolean flowerOpens() {
        return flowerOpens;
    }

    /**
     * Step 14: appends this frame's view records to {@code f} at {@code us}: the pose when {@code pose}, the truth when
     * {@code truthSet} (sim logs), the arc, the phase, and the booleans.
     */
    public void write(WpilogWriter f, long us, boolean pose, double xM, double yM, double headingRad, boolean truthSet,
                      double txM, double tyM, double tHeadingRad) {
        if (pose) {
            int o = WpiStruct.putPose2d(buf, 0, frame.x(xM, yM), frame.y(xM, yM), AScopeFrame.heading(headingRad));
            f.appendRaw(LogSchema.ID_ASCOPE_ROBOT, us, buf, 0, o);
        }
        if (truth && truthSet) {
            int o = WpiStruct.putPose2d(buf, 0, frame.x(txM, tyM), frame.y(txM, tyM), AScopeFrame.heading(tHeadingRad));
            f.appendRaw(LogSchema.ID_ASCOPE_TRUTH, us, buf, 0, o);
        }
        writeArc(f, us);
        if (phase != null && (resend || !phase.equals(lastPhase))) {
            f.appendString(LogSchema.ID_ASCOPE_PHASE, us, phase);
            lastPhase = phase;
        }
        boolean en = AScopeContract.enabled(phase);
        boolean au = AScopeContract.autonomous(phase);
        if (resend || en != lastEnabled || au != lastAuto) {
            f.appendBoolean(LogSchema.ID_DS_ENABLED, us, en);
            f.appendBoolean(LogSchema.ID_DS_AUTONOMOUS, us, au);
            lastEnabled = en;
            lastAuto = au;
        }
        resend = false;
    }

    private void writeArc(WpilogWriter f, long us) {
        int n = arc == null ? 0 : arc.count;
        if (n == 0) {
            if (lastArcN > 0 || resend) {
                f.appendRaw(LogSchema.ID_ASCOPE_PREDICTED, us, buf, 0, 0); // the arc ended: clear it
                lastArcN = 0;
            }
            return;
        }
        if (lastArcN > 0 && !resend && us - lastArcUs < ARC_PERIOD_US) {
            return; // the solver's arc moves every loop while a ball is held: 10 Hz is enough
        }
        int o = 0;
        for (int j = 0; j < n; j++) {
            double x = arc.x(j);
            double y = arc.y(j);
            o = WpiStruct.putTranslation3d(buf, o, frame.x(x, y), frame.y(x, y), arc.z(j));
        }
        f.appendRaw(LogSchema.ID_ASCOPE_PREDICTED, us, buf, 0, o);
        lastArcN = n;
        lastArcUs = us;
    }

    /** A frame was dropped: the next frame writes the phase, the booleans, and the arc again. */
    public void resend() {
        resend = true;
    }
}
