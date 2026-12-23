package org.firstinspires.ftc.teamcode.logging;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.MatchClock;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The viewer entries that {@link InputLog} adds to every frame, so Kinetic and AdvantageScope play a hub log as written
 * ({@link AScopeContract} names them). Meters and radians, FTC center frame. No allocation and no I/O.
 * <p>
 * Every frame with a valid pose writes the robot pose. The predicted arc is written at 10 Hz, and the match phase and the
 * two Driver Station booleans on change. The robot has no field timer, so the phase comes from the OpMode kind and the
 * time since its first RUNNING frame: {@code transition} is never written, and PIT and TUNING runs write no phase.
 * <p>
 * The {@link Autonomy} entries appear only once a source is set.
 */
public final class AScopeView {
    /** 10 Hz: the solver's arc moves every loop while a ball is held. */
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
    private final Autonomy autonomy = new Autonomy(LogSchema.ID_SCHEMA_POSE3D, false, frame);

    /** @param truth true for a sim log (writes the true pose) */
    public AScopeView(boolean truth) {
        this.truth = truth;
    }

    /** Source of the tracks and the ball map (null: none). */
    public void setWorld(WorldView w) {
        autonomy.setWorld(w);
    }

    /** The active path (null: none). */
    public void setPath(PathSource p) {
        autonomy.setPath(p);
    }

    /** The component rig (null, the default: no components entry). */
    public void setRig(Rig r) {
        autonomy.setRig(r);
    }

    /**
     * This loop's joints for the components entry (call before {@link #write}): turret and hood (rad), lift (m above its low
     * stop), shovel (rad), intake (m).
     */
    public void joints(double turretRad, double hoodRad, double liftM, double shovelRad, double intakeM) {
        autonomy.joints(turretRad, hoodRad, liftM, shovelRad, intakeM);
    }

    public Autonomy autonomy() {
        return autonomy;
    }

    /** The solver's arc, read at the end of every loop (null: none). */
    public void setArc(ShotArc a) {
        arc = a;
    }

    /** The most bytes one frame adds. */
    public static int worstFrameBytes() {
        int r = LogSchema.RECORD_OVERHEAD;
        return 2 * (WpiStruct.POSE2D_BYTES + r) + ShotArc.POINTS * WpiStruct.TRANSLATION3D_BYTES + r
                + PHASE_MAX_BYTES + r + 2 * (1 + r) + Autonomy.worstBytes(false);
    }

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

    /** Step 4: this loop's match phase. */
    public void match(MatchInputs m, long us) {
        boolean running = m.phase == MatchInputs.Phase.RUNNING;
        if (running && runStartUs < 0) {
            runStartUs = us;
        }
        double left = MatchClock.TELEOP_SEC;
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

    /** True for the one frame where a running TELEOP reaches 1:00 left, when FLOWER scoring opens. */
    public boolean flowerOpens() {
        return flowerOpens;
    }

    /** Step 14: appends this frame's viewer records. */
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
        autonomy.write(f, us);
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

    /** A frame was dropped: the next frame writes the on-change values again. */
    public void resend() {
        resend = true;
        autonomy.resend();
    }

    /**
     * The active path: cubic Bezier segments sharing their end points (control points {@code 3s} to {@code 3s + 3} for
     * segment {@code s}), meters in the Pedro frame. This pure package cannot import {@code nav.PathResult}, so the wiring
     * passes an adapter.
     */
    public interface PathSource {
        int MAX_SEGMENTS = 8;

        boolean pathValid();

        /** Bumped on every new path. */
        long pathSeq();

        int pathSegments();

        double pathX(int i);

        double pathY(int i);
    }

    /**
     * The belief entries: robot tracks, balls by kind, the active path, and the robot's moving parts, on ids from
     * {@code idBase}. The hub log and the sim's view recorder each hold one.
     * <p>
     * Each entry is started in the frame where its source first appears, so a log with no source set gets nothing. At most
     * one group is started or written per frame, in turn, which bounds the work. No allocation per frame.
     */
    public static final class Autonomy {
        /** 3 schemas, tracks, 4 ball kinds, path, components. */
        public static final int IDS = 10;
        public static final long TRACK_PERIOD_US = 100_000L;
        /** The shortest period; written on change. */
        public static final long COMPONENT_PERIOD_US = 50_000L;
        public static final int PATH_SAMPLES_PER_SEGMENT = 4;
        public static final int PATH_MAX_POINTS = PathSource.MAX_SEGMENTS * PATH_SAMPLES_PER_SEGMENT + 1;
        /** Smaller joint changes (rad or m) are not written again. */
        public static final double JOINT_EPS = 1e-4;
        /** A slower track is drawn facing +X instead of along its motion. */
        public static final double TRACK_HEADING_MIN_MPS = 0.1;

        static final int SLOT_TRACKS = 0;
        static final int SLOT_BALLS = 1;
        static final int SLOT_PATH = 2;
        static final int SLOT_COMPONENTS = 3;
        static final int SLOTS = 4;
        static final int KINDS = 4;
        /** Offsets from {@code idBase}; the first three ids are the schemas. */
        private static final int[] SLOT_ID = {3, 4, 8, 9};
        private static final int SCHEMA_FIRST = 4; // Quaternion, Rotation3d, Pose3d in WpiStruct.NAMES
        private static final String[] SCHEMA_NAMES = {WpiStruct.SCHEMA_PREFIX + WpiStruct.NAMES[SCHEMA_FIRST],
                WpiStruct.SCHEMA_PREFIX + WpiStruct.NAMES[SCHEMA_FIRST + 1],
                WpiStruct.SCHEMA_PREFIX + WpiStruct.NAMES[SCHEMA_FIRST + 2]};
        private static final double POLLEN_R = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        private static final double NECTAR_R = FieldConfig.PIECE_NECTAR_DIAMETER_M / 2.0;

        private final int idBase;
        private final boolean schemasInHeader;
        private final AScopeFrame frame;
        private final byte[] buf = new byte[dataBufBytes()];
        private final double[] pose = new double[7];
        private final double[] joint = new double[5];
        private final double[] lastJoint = new double[5];
        private final boolean[] started = new boolean[SLOTS];
        private final boolean[] startedNow = new boolean[SLOTS];
        private final boolean[] dirty = new boolean[SLOTS];
        private final long[] lastUs = new long[SLOTS];
        private final int[] lastBallN = new int[KINDS];
        private WorldView world;
        private PathSource path;
        private Rig rig;
        private boolean jointsSet;
        private boolean schemas;
        private boolean schemasNow;
        private int lastRobotN;
        private long lastPathSeq = Long.MIN_VALUE;
        private boolean lastPathValid;
        private int lastPathSegments = -1;
        private int next;
        /** Groups written and groups started so far (tests). */
        public long writes;
        public long starts;

        /** @param schemasInHeader true when the log's header already has the Quaternion, Rotation3d, and Pose3d schemas */
        public Autonomy(int idBase, boolean schemasInHeader, AScopeFrame frame) {
            this.idBase = idBase;
            this.schemasInHeader = schemasInHeader;
            this.frame = frame;
            Arrays.fill(dirty, true);
        }

        public void setWorld(WorldView w) {
            world = w;
        }

        public void setPath(PathSource p) {
            path = p;
        }

        public void setRig(Rig r) {
            rig = r;
        }

        public void joints(double turretRad, double hoodRad, double liftM, double shovelRad, double intakeM) {
            joint[AScopeContract.COMPONENT_TURRET] = turretRad;
            joint[AScopeContract.COMPONENT_HOOD] = hoodRad;
            joint[AScopeContract.COMPONENT_LIFT] = liftM;
            joint[AScopeContract.COMPONENT_SHOVEL] = shovelRad;
            joint[AScopeContract.COMPONENT_INTAKE] = intakeM;
            jointsSet = true;
        }

        /** The entry id of a slot's first entry. */
        private int id(int slot) {
            return idBase + SLOT_ID[slot];
        }

        public boolean started(int slot) {
            return started[slot];
        }

        public void write(WpilogWriter f, long us) {
            Arrays.fill(startedNow, false);
            schemasNow = false;
            for (int k = 0; k < SLOTS; k++) {
                int s = (next + k) % SLOTS;
                if (!has(s)) {
                    continue;
                }
                if (!started[s]) {
                    start(f, us, s);
                    next = s + 1;
                    return;
                }
                if (due(s, us) && writeSlot(f, us, s)) {
                    lastUs[s] = us;
                    dirty[s] = false;
                    writes++;
                    next = s + 1;
                    return;
                }
            }
        }

        /** The frame just written was dropped: start its new groups again, and write every group again. */
        public void resend() {
            for (int k = 0; k < SLOTS; k++) {
                if (startedNow[k]) {
                    started[k] = false;
                }
                startedNow[k] = false;
                dirty[k] = true;
            }
            if (schemasNow) {
                schemas = false;
            }
            schemasNow = false;
        }

        private boolean has(int s) {
            switch (s) {
                case SLOT_TRACKS:
                case SLOT_BALLS:
                    return world != null;
                case SLOT_PATH:
                    return path != null;
                default:
                    return rig != null && jointsSet;
            }
        }

        private boolean due(int s, long us) {
            switch (s) {
                case SLOT_TRACKS:
                case SLOT_BALLS:
                    return dirty[s] || us - lastUs[s] >= TRACK_PERIOD_US;
                case SLOT_PATH:
                    return dirty[s] || path.pathSeq() != lastPathSeq || path.pathValid() != lastPathValid
                            || path.pathSegments() != lastPathSegments;
                default:
                    if (dirty[s]) {
                        return true;
                    }
                    if (us - lastUs[s] < COMPONENT_PERIOD_US) {
                        return false;
                    }
                    for (int i = 0; i < joint.length; i++) {
                        if (Math.abs(joint[i] - lastJoint[i]) > JOINT_EPS) {
                            return true;
                        }
                    }
                    return false;
            }
        }

        private void start(WpilogWriter f, long us, int s) {
            switch (s) {
                case SLOT_TRACKS:
                    startSchemas(f, us);
                    f.start(id(s), AScopeContract.TRACK_ROBOTS, WpiStruct.POSE3D_ARRAY,
                            AScopeContract.META_TRACK_ROBOTS, us);
                    break;
                case SLOT_BALLS:
                    for (int k = 0; k < KINDS; k++) {
                        f.start(id(s) + k, AScopeContract.trackBallName(k), WpiStruct.TRANSLATION3D_ARRAY,
                                AScopeContract.trackBallMeta(k), us);
                    }
                    break;
                case SLOT_PATH:
                    f.start(id(s), AScopeContract.PATH_ACTIVE, WpiStruct.TRANSLATION3D_ARRAY, AScopeContract.META_PATH,
                            us);
                    break;
                default:
                    startSchemas(f, us);
                    f.start(id(s), AScopeContract.COMPONENTS, WpiStruct.POSE3D_ARRAY, AScopeContract.META_COMPONENTS,
                            us);
                    break;
            }
            started[s] = true;
            startedNow[s] = true;
            dirty[s] = true;
            starts++;
        }

        private void startSchemas(WpilogWriter f, long us) {
            if (schemas || schemasInHeader) {
                return;
            }
            for (int i = 0; i < 3; i++) {
                f.start(idBase + i, SCHEMA_NAMES[i], WpiStruct.TYPE_SCHEMA, "", us);
                f.appendString(idBase + i, us, WpiStruct.SCHEMAS[SCHEMA_FIRST + i]);
            }
            schemas = true;
            schemasNow = true;
        }

        private boolean writeSlot(WpilogWriter f, long us, int s) {
            switch (s) {
                case SLOT_TRACKS:
                    return writeTracks(f, us);
                case SLOT_BALLS:
                    return writeBalls(f, us);
                case SLOT_PATH:
                    return writePath(f, us);
                default:
                    return writeComponents(f, us);
            }
        }

        private boolean writeTracks(WpilogWriter f, long us) {
            int n = Math.min(world.robotCount(), WorldView.MAX_ROBOTS);
            if (n == 0 && lastRobotN == 0 && !dirty[SLOT_TRACKS]) {
                lastUs[SLOT_TRACKS] = us; // nothing to show, nothing to clear
                return false;
            }
            int o = 0;
            for (int i = 0; i < n; i++) {
                double x = world.robotXM(i);
                double y = world.robotYM(i);
                double vx = world.robotVxMps(i);
                double vy = world.robotVyMps(i);
                double h = 0.0;
                if (vx * vx + vy * vy > TRACK_HEADING_MIN_MPS * TRACK_HEADING_MIN_MPS) {
                    h = AScopeFrame.heading(StrictMath.atan2(vy, vx));
                }
                o = WpiStruct.putPose3d(buf, o, frame.x(x, y), frame.y(x, y), 0.0, StrictMath.cos(h / 2.0), 0.0, 0.0,
                        StrictMath.sin(h / 2.0));
            }
            f.appendRaw(id(SLOT_TRACKS), us, buf, 0, o);
            lastRobotN = n;
            return true;
        }

        private boolean writeBalls(WpilogWriter f, long us) {
            int n = Math.min(world.ballCount(), WorldView.MAX_BALLS);
            boolean wrote = false;
            for (int k = 0; k < KINDS; k++) {
                int o = 0;
                int m = 0;
                double z = k == BallKind.NECTAR_RED.ordinal() || k == BallKind.NECTAR_BLUE.ordinal() ? NECTAR_R
                        : POLLEN_R;
                for (int i = 0; i < n; i++) {
                    if (world.ballKind(i).ordinal() != k) {
                        continue;
                    }
                    double x = world.ballXM(i);
                    double y = world.ballYM(i);
                    o = WpiStruct.putTranslation3d(buf, o, frame.x(x, y), frame.y(x, y), z);
                    m++;
                }
                if (m > 0 || lastBallN[k] > 0 || dirty[SLOT_BALLS]) {
                    f.appendRaw(id(SLOT_BALLS) + k, us, buf, 0, o);
                    wrote = true;
                }
                lastBallN[k] = m;
            }
            if (!wrote) {
                lastUs[SLOT_BALLS] = us;
            }
            return wrote;
        }

        private boolean writePath(WpilogWriter f, long us) {
            PathSource p = path;
            boolean valid = p.pathValid();
            int segments = p.pathSegments();
            int segs = valid ? Math.max(0, Math.min(segments, PathSource.MAX_SEGMENTS)) : 0;
            int o = 0;
            for (int sg = 0; sg < segs; sg++) {
                int b = 3 * sg;
                for (int j = 0; j < PATH_SAMPLES_PER_SEGMENT; j++) {
                    double t = (double) j / PATH_SAMPLES_PER_SEGMENT;
                    double x = bezier(p.pathX(b), p.pathX(b + 1), p.pathX(b + 2), p.pathX(b + 3), t);
                    double y = bezier(p.pathY(b), p.pathY(b + 1), p.pathY(b + 2), p.pathY(b + 3), t);
                    o = WpiStruct.putTranslation3d(buf, o, frame.x(x, y), frame.y(x, y), 0.0);
                }
            }
            if (segs > 0) {
                double x = p.pathX(3 * segs);
                double y = p.pathY(3 * segs);
                o = WpiStruct.putTranslation3d(buf, o, frame.x(x, y), frame.y(x, y), 0.0);
            }
            f.appendRaw(id(SLOT_PATH), us, buf, 0, o);
            lastPathSeq = p.pathSeq();
            lastPathValid = valid;
            lastPathSegments = segments;
            return true;
        }

        private boolean writeComponents(WpilogWriter f, long us) {
            int o = 0;
            rig.update(joint);
            for (int i = 0; i < Rig.COMPONENTS; i++) {
                rig.get(i, pose);
                o = WpiStruct.putPose3d(buf, o, pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);
            }
            f.appendRaw(id(SLOT_COMPONENTS), us, buf, 0, o);
            System.arraycopy(joint, 0, lastJoint, 0, joint.length);
            return true;
        }

        static double bezier(double p0, double p1, double p2, double p3, double t) {
            double u = 1.0 - t;
            return u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 + t * t * t * p3;
        }

        private static int dataBufBytes() {
            return max(WorldView.MAX_BALLS * WpiStruct.TRANSLATION3D_BYTES,
                    PATH_MAX_POINTS * WpiStruct.TRANSLATION3D_BYTES,
                    WorldView.MAX_ROBOTS * WpiStruct.POSE3D_BYTES, Rig.COMPONENTS * WpiStruct.POSE3D_BYTES);
        }

        private static int max(int... values) {
            int m = 0;
            for (int v : values) {
                m = Math.max(m, v);
            }
            return m;
        }

        private static int startBytes(String name, String type, String meta) {
            return LogSchema.RECORD_OVERHEAD + 1 + 4 + 4 + WpilogWriter.utf8Length(name) + 4
                    + WpilogWriter.utf8Length(type) + 4 + WpilogWriter.utf8Length(meta);
        }

        /**
         * The most bytes one frame takes: one group's data or its start records, with the schemas unless
         * {@code schemasInHeader}.
         */
        public static int worstBytes(boolean schemasInHeader) {
            int r = LogSchema.RECORD_OVERHEAD;
            int schemaBytes = 0;
            if (!schemasInHeader) {
                for (int i = 0; i < 3; i++) {
                    schemaBytes += startBytes(SCHEMA_NAMES[i], WpiStruct.TYPE_SCHEMA, "") + r
                            + WpilogWriter.utf8Length(WpiStruct.SCHEMAS[SCHEMA_FIRST + i]);
                }
            }
            int ballStarts = 0;
            for (int k = 0; k < KINDS; k++) {
                ballStarts += startBytes(AScopeContract.trackBallName(k), WpiStruct.TRANSLATION3D_ARRAY,
                        AScopeContract.trackBallMeta(k));
            }
            return max(ballStarts,
                    schemaBytes + startBytes(AScopeContract.TRACK_ROBOTS, WpiStruct.POSE3D_ARRAY,
                            AScopeContract.META_TRACK_ROBOTS),
                    startBytes(AScopeContract.PATH_ACTIVE, WpiStruct.TRANSLATION3D_ARRAY, AScopeContract.META_PATH),
                    schemaBytes + startBytes(AScopeContract.COMPONENTS, WpiStruct.POSE3D_ARRAY,
                            AScopeContract.META_COMPONENTS),
                    WorldView.MAX_ROBOTS * WpiStruct.POSE3D_BYTES + r,
                    WorldView.MAX_BALLS * WpiStruct.TRANSLATION3D_BYTES + KINDS * r,
                    PATH_MAX_POINTS * WpiStruct.TRANSLATION3D_BYTES + r,
                    Rig.COMPONENTS * WpiStruct.POSE3D_BYTES + r);
        }
    }

    /**
     * Joint values to one robot-relative pose per moving part (robot frame: +x forward, +y left, +z up, m), in
     * {@link AScopeContract#componentName} order. Each part turns or slides about its own pivot by (joint - zero) x sign and
     * rides on its parent: the turret on the lift, the hood on the turret.
     */
    public static final class Rig {
        public static final int COMPONENTS = 5;
        public static final int YAW = 0;
        public static final int PITCH = 1;
        public static final int SLIDE_Z = 2;
        /** Parents first. */
        private static final int[] ORDER = {AScopeContract.COMPONENT_LIFT, AScopeContract.COMPONENT_TURRET,
                AScopeContract.COMPONENT_HOOD, AScopeContract.COMPONENT_SHOVEL, AScopeContract.COMPONENT_INTAKE};

        private final int[] type = {YAW, PITCH, SLIDE_Z, PITCH, SLIDE_Z};
        private final int[] parent = {AScopeContract.COMPONENT_LIFT, AScopeContract.COMPONENT_TURRET, -1, -1, -1};
        private final double[] px = new double[COMPONENTS];
        private final double[] py = new double[COMPONENTS];
        private final double[] pz = new double[COMPONENTS];
        private final double[] zero = new double[COMPONENTS];
        private final double[] sign = {1.0, 1.0, 1.0, 1.0, 1.0};
        /** Per component: translation (3) and quaternion w, x, y, z (4). */
        private final double[] all = new double[7 * COMPONENTS];

        /**
         * The pivots the generated config has (the hood turns about the shooter's main shaft [VERIFY]); the shovel pivot and
         * every other zero are placeholders at 0.
         */
        public static Rig standard() {
            Rig r = new Rig();
            r.pivot(AScopeContract.COMPONENT_TURRET, QbConfig.Turret.AXIS_X_M, QbConfig.Turret.AXIS_Y_M, 0.0);
            r.pivot(AScopeContract.COMPONENT_HOOD, QbConfig.Turret.AXIS_X_M + QbConfig.Shooter.MAIN_SHAFT_X_M,
                    QbConfig.Turret.AXIS_Y_M, QbConfig.Shooter.MAIN_SHAFT_Z_M);
            r.zero(AScopeContract.COMPONENT_HOOD, QbConfig.Hood.STOP_LOW_RAD);
            r.sign[AScopeContract.COMPONENT_HOOD] = -1.0; // a higher hood angle tips the hood up, +x toward +z
            return r;
        }

        /** A component's pivot in the robot frame with every joint at zero (m). */
        public Rig pivot(int component, double x, double y, double z) {
            px[component] = x;
            py[component] = y;
            pz[component] = z;
            return this;
        }

        /** A component's joint value in the model's pose (rad or m). */
        public Rig zero(int component, double value) {
            zero[component] = value;
            return this;
        }

        /** Component {@code c}'s pose for {@code joints} into {@code out}: x, y, z, then the quaternion w, x, y, z. */
        public void pose(int c, double[] joints, double[] out) {
            update(joints);
            get(c, out);
        }

        /** Computes every component's pose (read them with {@link #get}). */
        public void update(double[] joints) {
            for (int k = 0; k < COMPONENTS; k++) {
                local(ORDER[k], joints);
            }
        }

        /** Component {@code c}'s pose from the last {@link #update}, as {@link #pose} orders it. */
        public void get(int c, double[] out) {
            System.arraycopy(all, 7 * c, out, 0, 7);
        }

        /** Fills {@code all} for component {@code i} (its parent already done). */
        private void local(int i, double[] joints) {
            double a = sign[i] * (joints[i] - zero[i]);
            double tx = 0.0;
            double ty = 0.0;
            double tz = 0.0;
            double qw = 1.0;
            double qx = 0.0;
            double qy = 0.0;
            double qz = 0.0;
            if (type[i] == SLIDE_Z) {
                tz = a;
            } else {
                qw = StrictMath.cos(a / 2.0);
                double c = StrictMath.cos(a);
                double s = StrictMath.sin(a);
                double rx;
                double ry;
                double rz;
                if (type[i] == YAW) {
                    qz = StrictMath.sin(a / 2.0);
                    rx = c * px[i] - s * py[i];
                    ry = s * px[i] + c * py[i];
                    rz = pz[i];
                } else {
                    qy = StrictMath.sin(a / 2.0);
                    rx = c * px[i] + s * pz[i];
                    ry = py[i];
                    rz = -s * px[i] + c * pz[i];
                }
                tx = px[i] - rx; // rotation about the pivot: t = p - R p
                ty = py[i] - ry;
                tz = pz[i] - rz;
            }
            int o = 7 * i;
            int pa = parent[i];
            if (pa < 0) {
                all[o] = tx;
                all[o + 1] = ty;
                all[o + 2] = tz;
                all[o + 3] = qw;
                all[o + 4] = qx;
                all[o + 5] = qy;
                all[o + 6] = qz;
                return;
            }
            // parent then local: t = tp + Rp t, q = qp q
            int p = 7 * pa;
            double pw = all[p + 3];
            double pxq = all[p + 4];
            double pyq = all[p + 5];
            double pzq = all[p + 6];
            double ix = pw * tx + pyq * tz - pzq * ty;
            double iy = pw * ty + pzq * tx - pxq * tz;
            double iz = pw * tz + pxq * ty - pyq * tx;
            double iw = -pxq * tx - pyq * ty - pzq * tz;
            double rx = ix * pw + iw * -pxq + iy * -pzq - iz * -pyq;
            double ry = iy * pw + iw * -pyq + iz * -pxq - ix * -pzq;
            double rz = iz * pw + iw * -pzq + ix * -pyq - iy * -pxq;
            all[o] = all[p] + rx;
            all[o + 1] = all[p + 1] + ry;
            all[o + 2] = all[p + 2] + rz;
            all[o + 3] = pw * qw - pxq * qx - pyq * qy - pzq * qz;
            all[o + 4] = pw * qx + pxq * qw + pyq * qz - pzq * qy;
            all[o + 5] = pw * qy - pxq * qz + pyq * qw + pzq * qx;
            all[o + 6] = pw * qz + pxq * qy - pyq * qx + pzq * qw;
        }
    }
}
