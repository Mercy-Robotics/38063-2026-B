package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.LogMetadataJson;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.firstinspires.ftc.teamcode.shot.ShotStep;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.ball.MatchTimeline;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.sim.world.SimArena;
import org.firstinspires.ftc.teamcode.world.WorldView;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Locale;

/**
 * One WPILOG per sim run for Kinetic and AdvantageScope: truth and belief on a 20 ms grid. Read only, so the state
 * hash matches with it off. {@code AScope/*} entries are the viewer contract (FTC center frame, m, rad); {@code
 * Sim/*} use in and deg; {@code /Field/*} are frame P. Poses and clock every frame, everything else on change.
 */
public final class SimRecorder {
    /** The frame grid (50 Hz of sim time). */
    public static final long FRAME_NS = 20_000_000L;
    public static final double M_TO_IN = 1.0 / 0.0254;
    /** The predicted arc's rate while it is shown (10 Hz). */
    public static final long ARC_PERIOD_US = 100_000L;

    public static final String FIELD_TRUTH = "/Field/Truth";
    public static final String FIELD_ROBOT = "/Field/Robot";
    public static final String MARKS = "Kinetic/Marks";
    public static final String META = "Sim/Meta";
    public static final String PARTNER = "Sim/Partner/Pose";
    public static final String[] HIVE_NAMES = {"Red", "Blue"};

    private MatchRunner runner;

    /** The next OpMode's robot on the same world. */
    public void follow(MatchRunner next) {
        runner = next;
    }

    private final SimWorld world;
    private final BallWorld balls;
    public final AScopeFrame frame;
    public final HiveView hiveView;
    public final PieceLayout layout;
    /** Checks every drawn ball, every frame. */
    public final PieceAudit audit = new PieceAudit();
    public final FlightTrack tracks;
    private final WpilogWriter w = WpilogWriter.growable();
    private final long startNs;
    private long nextFrameNs;
    /** Frames written. */
    public long frames;

    // entry ids
    private int nextId;
    private final int idTruth2d;
    private final int idRobot2d;
    private final int idFieldTruth;
    private final int idFieldRobot;
    private final int[] idPieces3d = new int[PieceLayout.KINDS];
    private final int[] idPieces = new int[PieceLayout.KINDS];
    private final int[] idPieceIds = new int[PieceLayout.KINDS];
    private final int[] idPieceState = new int[PieceLayout.KINDS];
    private final int[] idHiveAngle = new int[2];
    private final int[] idHiveTip = new int[2];
    private final int[] idHiveMoving = new int[2];
    private final int[] idHiveUp = new int[2];
    private final int idTrueArc3d;
    private final int idTrueArc;
    private final int idLanding;
    private final int idArc3d;
    private final int idArc;
    private final int idLift;
    private final int idTurret;
    private final int idHood;
    private final int idShovel;
    private final int idFlywheel;
    private final int idPartner;
    private final int idPhaseA;
    private final int idDsEnabled;
    private final int idDsAuto;
    private final int idPhase;
    private final int idTimeS;
    private final int idLeftS;
    private final int idScore;
    private final int idLaunches;
    private final int idMade;
    private final int idFired;
    private final int idMarks;
    private final int idMeta;
    /** What the robot believes: tags in view, tags in the last fix, each HIVE as {up CELL on the audience side, confidence, mid-tip}. */
    private final int idTagsSeen;
    private final int idTagsUsed;
    private final int[] idHiveBelief = new int[2];
    private final int idBoxes;
    private final int idTask;
    private final double[] boxes = new double[1 + 6 * org.firstinspires.ftc.teamcode.io.WebcamInputs.MAX_DETECTIONS];
    private long lastFrameKey = -1;
    private java.util.function.Supplier<String> task;
    private String lastTask = "";
    private final double[] belief = new double[LimelightInputs.MAX_TAGS];
    private final int idPartner3d;
    private final int idOpponents;
    private boolean agentsStarted;
    /** The autonomy entries (tracks, ball map, path, components) on this log's ids. */
    public final AScopeView.Autonomy autonomy;

    // last written values (on-change entries)
    private final Last[] lastPieces3d = new Last[PieceLayout.KINDS];
    private final Last[] lastPieces = new Last[PieceLayout.KINDS];
    private final Last[] lastPieceIds = new Last[PieceLayout.KINDS];
    private final Last[] lastPieceState = new Last[PieceLayout.KINDS];
    private final Last[] lastHiveAngle = new Last[2];
    private final Last[] lastHiveTip = new Last[2];
    private final Last[] lastHiveUp = new Last[2];
    private final boolean[] lastHiveMoving = new boolean[2];
    private final Last lastTrueArc = new Last(3 * FlightTrack.MAX_POINTS);
    private final Last lastLanding = new Last(3);
    private final Last lastArc = new Last(3 * ShotArc.POINTS);
    private final Last lastJoints = new Last(5);
    private final Last lastPartner = new Last(3);
    private final Last lastPartner3d = new Last(3);
    private final Last lastOpponents = new Last(3 * 4);
    private final Last lastScore = new Last(2);
    private final Last lastShots = new Last(2);
    private long lastArcUs;
    private String lastPhase = "";
    private String lastPhaseA;
    /** TELEOP seconds left at the previous frame (the FLOWER-opens mark fires once, as the clock crosses 1:00). */
    private double prevLeftS = Double.POSITIVE_INFINITY;
    private boolean lastDsEnabled;
    private boolean lastDsAuto;
    private boolean lastFired;
    private boolean started;
    private int launchesSeen;

    // scratch
    private final byte[] bytes = new byte[Math.max(PieceLayout.CAPACITY * WpiStruct.POSE3D_BYTES,
            FlightTrack.MAX_POINTS * WpiStruct.TRANSLATION3D_BYTES)];
    private final double[] d = new double[Math.max(4 * PieceLayout.CAPACITY, 3 * FlightTrack.MAX_POINTS)];
    private final double[] q = new double[4];
    private final int[] cell3 = new int[3];

    /**
     * Records {@code runner}'s world from now (time 0); {@code scenario} names the run. Always the manual frame.
     */
    public SimRecorder(MatchRunner runner, String scenario) {
        this(runner, scenario, AScopeFrame.manual());
    }

    public SimRecorder(MatchRunner runner, String scenario, AScopeFrame frame) {
        this(runner, scenario, frame, HiveView.fromSystem(frame));
    }

    public SimRecorder(MatchRunner runner, String scenario, AScopeFrame frame, HiveView hiveView) {
        this.runner = runner;
        this.world = runner.world;
        this.balls = world.balls();
        this.frame = frame;
        this.hiveView = hiveView;
        this.layout = new PieceLayout(hiveView);
        this.tracks = new FlightTrack(BallWorld.CAPACITY);
        if (balls != null && balls.launcher().watcher == null) {
            balls.launcher().watcher = tracks;
        }
        startNs = world.nowNs();
        nextFrameNs = startNs;
        for (int k = 0; k < PieceLayout.KINDS; k++) {
            lastPieces3d[k] = new Last(4 * PieceLayout.CAPACITY + PieceLayout.CAPACITY);
            lastPieces[k] = new Last(3 * PieceLayout.CAPACITY);
            lastPieceIds[k] = new Last(PieceLayout.CAPACITY);
            lastPieceState[k] = new Last(PieceLayout.CAPACITY);
        }
        for (int h = 0; h < 2; h++) {
            lastHiveAngle[h] = new Last(1);
            lastHiveTip[h] = new Last(1);
            lastHiveUp[h] = new Last(2);
        }

        w.header("{\"source\":\"queenbee\",\"format\":\"simview\",\"design\":\"SIM-3D-DESIGN 3.3 and 3.4\"}");
        nextId = WpiStruct.writeSchemas(w, 1);
        String in = "in";
        idTruth2d = start(AScopeContract.TRUTH, WpiStruct.POSE2D, AScopeContract.META_TRUTH);
        idRobot2d = start(AScopeContract.ROBOT, WpiStruct.POSE2D, AScopeContract.META_ROBOT);
        idFieldTruth = start(FIELD_TRUTH, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"));
        idFieldRobot = start(FIELD_ROBOT, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"));
        for (int k = 0; k < PieceLayout.KINDS; k++) {
            String kn = PieceLayout.KIND_NAMES[k];
            idPieces3d[k] = start(AScopeContract.PIECE_NAMES[k], WpiStruct.POSE3D_ARRAY, AScopeContract.META_PIECES[k]);
            idPieces[k] = start("Sim/Pieces/" + kn, WpilogWriter.TYPE_DOUBLE_ARRAY,
                    LogMetadataJson.value(null, "Sim", in));
            idPieceIds[k] = start("Sim/Pieces/" + kn + "Ids", WpilogWriter.TYPE_DOUBLE_ARRAY,
                    LogMetadataJson.value(null, "Sim", null));
            idPieceState[k] = start("Sim/Pieces/" + kn + "State", WpilogWriter.TYPE_DOUBLE_ARRAY,
                    LogMetadataJson.value(null, "Sim", null));
        }
        for (int h = 0; h < 2; h++) {
            idHiveAngle[h] = start(AScopeContract.HIVE_NAMES[h], WpilogWriter.TYPE_DOUBLE, AScopeContract.META_HIVES[h]);
        }
        for (int h = 0; h < 2; h++) {
            String p = "Sim/Hive/" + HIVE_NAMES[h] + "/";
            idHiveTip[h] = start(p + "Tip", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", null));
            idHiveMoving[h] = start(p + "Moving", WpilogWriter.TYPE_BOOLEAN, LogMetadataJson.value(null, "Sim", null));
            idHiveUp[h] = start(p + "UpCount", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Sim", null));
        }
        idTrueArc3d = start(AScopeContract.TRUE_ARC, WpiStruct.TRANSLATION3D_ARRAY, AScopeContract.META_SHOT);
        idTrueArc = start("Sim/Shot/TrueArc", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Sim", in));
        idLanding = start("Sim/Shot/Landing", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Sim", in));
        idArc3d = start(AScopeContract.PREDICTED_ARC, WpiStruct.TRANSLATION3D_ARRAY, AScopeContract.META_SHOT);
        idArc = start("Shot/Arc3d", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Shot", in));
        idLift = start("Sim/Truth/Lift", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", in));
        idTurret = start("Sim/Truth/Turret", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", "deg"));
        idHood = start("Sim/Truth/Hood", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", "deg"));
        idShovel = start("Sim/Truth/Shovel", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", "deg"));
        idFlywheel = start("Sim/Truth/FlywheelRadPerS", WpilogWriter.TYPE_DOUBLE,
                LogMetadataJson.value(null, "Sim", "rad/s"));
        idPartner = start(PARTNER, WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Sim", null));
        idPhaseA = start(AScopeContract.PHASE, WpilogWriter.TYPE_STRING, AScopeContract.META_PHASE);
        idDsEnabled = start(AScopeContract.DS_ENABLED, WpilogWriter.TYPE_BOOLEAN, AScopeContract.META_DS);
        idDsAuto = start(AScopeContract.DS_AUTONOMOUS, WpilogWriter.TYPE_BOOLEAN, AScopeContract.META_DS);
        idPhase = start("Sim/Match/Phase", WpilogWriter.TYPE_STRING, LogMetadataJson.value(null, "Sim", null));
        idTimeS = start("Sim/Match/TimeS", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", "s"));
        idLeftS = start("Sim/Match/LeftS", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", "s"));
        idScore = start("Sim/Referee/Score", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Sim", null));
        idLaunches = start("Sim/Shot/Launches", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", null));
        idMade = start("Sim/Shot/Made", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Sim", null));
        idFired = start("Sim/Shot/Fired", WpilogWriter.TYPE_BOOLEAN, LogMetadataJson.value(null, "Sim", null));
        idMarks = start(MARKS, WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS);
        idMeta = start(META, WpilogWriter.TYPE_STRING, LogMetadataJson.value(null, "Sim", null));
        w.appendString(idMeta, 0, meta(scenario));
        idTagsSeen = start("Belief/Tags/Seen", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Belief", null));
        idTagsUsed = start("Belief/Tags/Used", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Belief", null));
        idHiveBelief[TagMap.HIVE_RED] = start("Belief/Hive/Red", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Belief", null));
        idHiveBelief[TagMap.HIVE_BLUE] = start("Belief/Hive/Blue", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Belief", null));
        idBoxes = start("Belief/Webcam/Boxes", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.value(null, "Belief", null));
        idTask = start("Belief/Task", WpilogWriter.TYPE_STRING, LogMetadataJson.value(null, "Belief", null));
        idPartner3d = nextId++; // started with the first agents
        idOpponents = nextId++;
        autonomy = new AScopeView.Autonomy(nextId, true, frame); // the header has every struct schema
        nextId += AScopeView.Autonomy.IDS;
    }

    /** The robot's world model for the tracks and the ball map (null: none). */
    public void setWorld(WorldView view) {
        autonomy.setWorld(view);
    }

    /** What the robot is doing now, as text. */
    public void setTask(java.util.function.Supplier<String> now) {
        task = now;
    }

    /** The webcam frame's boxes: capture time (us), then x, y, w, h (px), class, and ball count for each. */
    private void writeBoxes(long us) {
        org.firstinspires.ftc.teamcode.io.WebcamInputs c = runner.robot.inputs().webcam;
        if (c.connected && c.frameKey != lastFrameKey) {
            lastFrameKey = c.frameKey;
            int n = 0;
            boxes[n++] = (c.captureNs - startNs) / 1000L;
            for (int i = 0; i < c.count; i++) {
                boxes[n++] = c.detX[i];
                boxes[n++] = c.detY[i];
                boxes[n++] = c.detW[i];
                boxes[n++] = c.detH[i];
                boxes[n++] = c.detClass[i];
                boxes[n++] = c.countEst[i];
            }
            w.appendDoubles(idBoxes, us, boxes, n);
        }
        String now = task == null ? "" : task.get();
        if (!now.equals(lastTask)) {
            lastTask = now;
            w.appendString(idTask, us, now);
        }
    }

    /** The robot's active path (null: none). */
    public void setPath(PathResult path) {
        autonomy.setPath(path == null ? null : new PathResultSource(path));
    }

    /** A local component rig for the robot's joints (null: none). */
    public void setRig(AScopeView.Rig rig) {
        autonomy.setRig(rig);
    }

    private int start(String name, String type, String metadata) {
        int id = nextId++;
        w.start(id, name, type, metadata, 0);
        return id;
    }

    /** The {@code Sim/Meta} JSON. */
    private String meta(String scenario) {
        boolean manual = hiveView.isManual() && frame.isManual();
        return String.format(Locale.ROOT, "{\"scenario\":\"%s\",\"seed\":%d,\"codeVersion\":\"%s\",\"configHash\":\"%s\","
                        + "\"fieldModel\":\"%s\",\"robotModel\":\"\",\"hiveMode\":\"RULE\",\"halfSwingDeg\":%.6f,"
                        + "\"frameCenterM\":%.6f,\"frameHz\":%d}",
                scenario.replace("\"", "'"), world.options.seed, codeVersion(), QbConfig.Meta.CONFIG_HASH,
                manual ? "manual" : "local-override", StrictMath.toDegrees(hiveView.halfSwingRad), frame.centerM,
                (int) (1_000_000_000L / FRAME_NS));
    }

    private static String codeVersion() {
        String v = System.getProperty("queenbee.codeVersion");
        return v == null || v.isEmpty() ? "dev" : v;
    }

    // ---- frames

    /** Call after every robot loop: writes a frame when the sim clock reached the next grid point. */
    public void tick() {
        long now = world.nowNs();
        if (now < nextFrameNs) {
            return;
        }
        frame(now);
        while (nextFrameNs <= now) {
            nextFrameNs += FRAME_NS;
        }
    }

    /** Writes one frame at sim time {@code now} (ns). */
    public void frame(long now) {
        long us = Math.max(0L, (now - startNs) / 1000L);
        frames++;
        SimChassis c = world.chassis;
        RobotState rs = runner.robot.state();

        // poses, every frame (the belief once the robot has a valid pose)
        int o = WpiStruct.putPose2d(bytes, 0, frame.x(c.xM, c.yM), frame.y(c.xM, c.yM), AScopeFrame.heading(c.headingRad));
        w.appendRaw(idTruth2d, us, bytes, 0, o);
        w.appendPose(idFieldTruth, us, c.xM, c.yM, c.headingRad);
        if (rs.poseValid) { // no ghost at the corner before the robot has a pose
            o = WpiStruct.putPose2d(bytes, 0, frame.x(rs.xM, rs.yM), frame.y(rs.xM, rs.yM),
                    AScopeFrame.heading(rs.headingRad));
            w.appendRaw(idRobot2d, us, bytes, 0, o);
            w.appendPose(idFieldRobot, us, rs.xM, rs.yM, rs.headingRad);
        }

        writeBoxes(us);
        LimelightInputs ll = runner.robot.inputs().limelight;
        int seen = ll.valid ? ll.tagCount : 0;
        for (int i = 0; i < seen; i++) {
            belief[i] = ll.tagId[i];
        }
        w.appendDoubles(idTagsSeen, us, belief, seen);
        int used = 0;
        for (int id = TagMap.ID_MIN; id < TagMap.ID_MIN + 16; id++) {
            if ((rs.loc.fixTagMask & TagMap.bit(id)) != 0) {
                belief[used++] = id;
            }
        }
        w.appendDoubles(idTagsUsed, us, belief, used);
        if (runner.robot.localization() != null) {
            HiveModel hm = runner.robot.localization().hives();
            for (int h = 0; h < 2; h++) {
                belief[0] = hm.audUp(h) ? 1.0 : 0.0;
                belief[1] = hm.confidence(h);
                belief[2] = hm.midTip(h, now) ? 1.0 : 0.0;
                w.appendDoubles(idHiveBelief[h], us, belief, 3);
            }
        }

        // HIVEs
        Hives hives = world.hives();
        for (int h = 0; h < 2; h++) {
            double s = hives.tipStateAt(h, now);
            d[0] = hiveView.angle(s);
            if (lastHiveAngle[h].changed(d, 1)) {
                w.appendDouble(idHiveAngle[h], us, d[0]);
            }
            d[0] = s;
            if (lastHiveTip[h].changed(d, 1)) {
                w.appendDouble(idHiveTip[h], us, s);
            }
            boolean moving = hives.movingAt(h, now);
            if (!started || moving != lastHiveMoving[h]) {
                w.appendBoolean(idHiveMoving[h], us, moving);
                lastHiveMoving[h] = moving;
            }
            hives.cellContents(h, hives.audUpAt(h, now), now, cell3);
            d[0] = cell3[0];
            d[1] = cell3[1] + cell3[2];
            if (lastHiveUp[h].changed(d, 2)) {
                w.appendDoubles(idHiveUp[h], us, d, 2);
            }
        }

        // pieces
        if (balls != null) {
            layout.layout(balls, hives, c, tracks, now);
            audit.tick(balls, layout, c, now);
            for (int k = 0; k < PieceLayout.KINDS; k++) {
                writePieces(k, us);
            }
        }

        // arcs
        writeTrueArc(now, us);
        writePredictedArc(us);

        // truth joints
        d[0] = world.liftM() * M_TO_IN;
        d[1] = StrictMath.toDegrees(world.turretRad());
        d[2] = StrictMath.toDegrees(world.hoodRad());
        d[3] = world.shovelAlphaDeg();
        d[4] = world.flywheelMainRadPerS();
        if (lastJoints.changed(d, 5)) {
            w.appendDouble(idLift, us, d[0]);
            w.appendDouble(idTurret, us, d[1]);
            w.appendDouble(idHood, us, d[2]);
            w.appendDouble(idShovel, us, d[3]);
            w.appendDouble(idFlywheel, us, d[4]);
        }

        // arena agents (truth), and the partner: the arena's partner agent, else the static partner box
        boolean agentPartner = writeAgents(us);
        if (agentPartner || world.partnerPose(d)) {
            d[0] *= M_TO_IN;
            d[1] *= M_TO_IN;
            d[2] = StrictMath.toDegrees(d[2]);
            if (lastPartner.changed(d, 3)) {
                w.appendDoubles(idPartner, us, d, 3);
            }
        }

        // autonomy belief entries and the components (at most one group per frame)
        autonomy.joints(world.turretRad(), world.hoodRad(), world.liftM(), StrictMath.toRadians(world.shovelAlphaDeg()),
                0.0);
        autonomy.write(w, us);

        // match, score, shots
        writeMatch(now, us);
        started = true;
    }

    /**
     * Writes {@code AScope/Field/Partner} and {@code Opponents} from the arena's agents (started in the first frame with
     * agents); returns true with the partner agent's pose (x, y m, heading rad) in {@code d[0..2]} when there is one.
     */
    private boolean writeAgents(long us) {
        SimArena arena = world.arena;
        int n = arena.agentCount();
        if (n == 0) {
            return false;
        }
        if (!agentsStarted) {
            w.start(idPartner3d, AScopeContract.PARTNER, WpiStruct.POSE3D, AScopeContract.META_PARTNER, us);
            w.start(idOpponents, AScopeContract.OPPONENTS, WpiStruct.POSE3D_ARRAY, AScopeContract.META_OPPONENTS, us);
            agentsStarted = true;
        }
        SimAgent partner = null;
        int m = 0;
        for (int i = 0; i < n; i++) {
            SimAgent a = arena.agent(i);
            if (a.partner && partner == null) {
                partner = a;
            } else if (m < 4) {
                d[3 * m] = a.xM;
                d[3 * m + 1] = a.yM;
                d[3 * m + 2] = a.headingRad;
                m++;
            }
        }
        if (lastOpponents.changed(d, 3 * m)) {
            int o = 0;
            for (int j = 0; j < m; j++) {
                o = pose3d(o, d[3 * j], d[3 * j + 1], d[3 * j + 2]);
            }
            w.appendRaw(idOpponents, us, bytes, 0, o);
        }
        if (partner == null) {
            return false;
        }
        d[0] = partner.xM;
        d[1] = partner.yM;
        d[2] = partner.headingRad;
        if (lastPartner3d.changed(d, 3)) {
            int o = pose3d(0, d[0], d[1], d[2]);
            w.appendRaw(idPartner3d, us, bytes, 0, o);
        }
        return true;
    }

    /** A frame-P pose as a floor Pose3d in the FTC center frame into {@code bytes} at {@code o}. */
    private int pose3d(int o, double x, double y, double headingRad) {
        double h = AScopeFrame.heading(headingRad);
        return WpiStruct.putPose3d(bytes, o, frame.x(x, y), frame.y(x, y), 0.0, StrictMath.cos(h / 2.0), 0.0, 0.0,
                StrictMath.sin(h / 2.0));
    }

    private void writePieces(int k, long us) {
        int n = layout.n[k];
        double[] pos = layout.pos[k];
        double[] qu = layout.quat[k];
        // one change check over positions and orientations together
        for (int j = 0; j < n; j++) {
            d[3 * j] = pos[3 * j];
            d[3 * j + 1] = pos[3 * j + 1];
            d[3 * j + 2] = pos[3 * j + 2];
        }
        boolean moved = lastPieces[k].changed(d, 3 * n);
        for (int j = 0; j < 4 * n; j++) {
            d[j] = qu[j];
        }
        boolean turned = lastPieces3d[k].changed(d, 4 * n);
        if (moved || turned || !started) {
            int o = 0;
            for (int j = 0; j < n; j++) {
                double x = pos[3 * j];
                double y = pos[3 * j + 1];
                AScopeFrame.rotation(qu[4 * j], qu[4 * j + 1], qu[4 * j + 2], qu[4 * j + 3], q, 0);
                o = WpiStruct.putPose3d(bytes, o, frame.x(x, y), frame.y(x, y), pos[3 * j + 2], q[0], q[1], q[2], q[3]);
            }
            w.appendRaw(idPieces3d[k], us, bytes, 0, o);
            for (int j = 0; j < 3 * n; j++) {
                d[j] = pos[j] * M_TO_IN;
            }
            w.appendDoubles(idPieces[k], us, d, 3 * n);
        }
        for (int j = 0; j < n; j++) {
            d[j] = layout.ids[k][j];
        }
        if (lastPieceIds[k].changed(d, n)) {
            w.appendDoubles(idPieceIds[k], us, d, n);
        }
        for (int j = 0; j < n; j++) {
            d[j] = layout.state[k][j];
        }
        if (lastPieceState[k].changed(d, n)) {
            w.appendDoubles(idPieceState[k], us, d, n);
        }
    }

    private void writeTrueArc(long now, long us) {
        int n = 0;
        int slot = tracks.lastSlot();
        if (tracks.arcShown(now)) {
            n = tracks.count(slot);
            System.arraycopy(tracks.points(slot), 0, d, 0, 3 * n);
        }
        if (!lastTrueArc.changed(d, 3 * n)) {
            return;
        }
        int o = 0;
        for (int j = 0; j < n; j++) {
            double x = d[3 * j];
            double y = d[3 * j + 1];
            o = WpiStruct.putTranslation3d(bytes, o, frame.x(x, y), frame.y(x, y), d[3 * j + 2]);
        }
        w.appendRaw(idTrueArc3d, us, bytes, 0, o);
        for (int j = 0; j < 3 * n; j++) {
            d[j] *= M_TO_IN;
        }
        w.appendDoubles(idTrueArc, us, d, 3 * n);
        if (n > 0) {
            double[] p = tracks.points(slot);
            d[0] = p[3 * (n - 1)] * M_TO_IN;
            d[1] = p[3 * (n - 1) + 1] * M_TO_IN;
            d[2] = p[3 * (n - 1) + 2] * M_TO_IN;
            if (lastLanding.changed(d, 3)) {
                w.appendDoubles(idLanding, us, d, 3);
            }
        }
    }

    private void writePredictedArc(long us) {
        ShotStep step = runner.robot.shotStep();
        ShotArc arc = step == null ? null : step.solver().arc;
        int n = arc == null ? 0 : arc.count;
        for (int j = 0; j < n; j++) {
            d[3 * j] = arc.x(j);
            d[3 * j + 1] = arc.y(j);
            d[3 * j + 2] = arc.z(j);
        }
        if (n > 0 && lastArc.n > 0 && us - lastArcUs < ARC_PERIOD_US) {
            return; // the solver's arc moves every loop while a ball is held: 10 Hz is enough
        }
        if (!lastArc.changed(d, 3 * n)) {
            return;
        }
        lastArcUs = us;
        int o = 0;
        for (int j = 0; j < n; j++) {
            double x = d[3 * j];
            double y = d[3 * j + 1];
            o = WpiStruct.putTranslation3d(bytes, o, frame.x(x, y), frame.y(x, y), d[3 * j + 2]);
        }
        w.appendRaw(idArc3d, us, bytes, 0, o);
        for (int j = 0; j < 3 * n; j++) {
            d[j] *= M_TO_IN;
        }
        w.appendDoubles(idArc, us, d, 3 * n);
    }

    private void writeMatch(long now, long us) {
        double t = (now - startNs) * 1e-9;
        w.appendDouble(idTimeS, us, t);
        String phase;
        String phaseA;
        double left;
        if (balls != null) {
            MatchTimeline clock = balls.clock;
            left = clock.leftS(now);
            phase = clock.ended(now) ? "END" : clock.inTeleop(now) ? "TELEOP" : clock.inTransition(now) ? "TRANSITION"
                    : "INIT";
            phaseA = AScopeContract.phase(false, clock.inTransition(now), clock.inTeleop(now), left, clock.ended(now));
        } else {
            left = MatchTimeline.TELEOP_S;
            switch (runner.robot.state().matchPhase) {
                case RUNNING:
                    phase = "RUNNING";
                    break;
                case STOPPED:
                    phase = "END";
                    break;
                default:
                    phase = "INIT";
                    break;
            }
            // no match clock: AUTO or TELEOP by OpMode kind
            boolean running = "RUNNING".equals(phase);
            boolean auto = runner.kind() == MatchInputs.Kind.AUTO;
            phaseA = AScopeContract.phase(running && auto, false, running && !auto, MatchTimeline.TELEOP_S,
                    "END".equals(phase));
        }
        w.appendDouble(idLeftS, us, left);
        boolean teleopNow = balls != null && balls.clock.inTeleop(now);
        if (AScopeContract.flowerOpens(teleopNow, prevLeftS, left)) {
            // FLOWER scoring opens at 1:00 left: a mark, not a phase (the phase changes to endgame at 0:20)
            w.appendMark(idMarks, us, AScopeContract.MARK_KIND, AScopeContract.FLOWER_LABEL, AScopeContract.FLOWER_DATA);
        }
        if (teleopNow) {
            prevLeftS = left;
        }
        if (phaseA != null && !phaseA.equals(lastPhaseA)) {
            w.appendString(idPhaseA, us, phaseA);
            // the practice mark is the contract phase itself, so the timelines agree
            w.appendMark(idMarks, us, "practice", phaseA.toUpperCase(Locale.ROOT),
                    "{\"phase\":\"" + phaseA + "\"}");
            lastPhaseA = phaseA;
        }
        boolean en = AScopeContract.enabled(phaseA);
        boolean au = AScopeContract.autonomous(phaseA);
        if (!started || en != lastDsEnabled || au != lastDsAuto) {
            w.appendBoolean(idDsEnabled, us, en);
            w.appendBoolean(idDsAuto, us, au);
            lastDsEnabled = en;
            lastDsAuto = au;
        }
        if (!phase.equals(lastPhase)) {
            w.appendString(idPhase, us, phase);
            lastPhase = phase;
        }
        Hives hives = world.hives();
        d[0] = score(hives, Hives.RED, now);
        d[1] = score(hives, Hives.BLUE, now);
        if (lastScore.changed(d, 2)) {
            w.appendDoubles(idScore, us, d, 2);
        }
        int launches = balls == null ? 0 : balls.launcher().launches;
        int made = balls == null ? 0 : balls.launcher().made;
        d[0] = launches;
        d[1] = made;
        if (lastShots.changed(d, 2)) {
            w.appendDouble(idLaunches, us, launches);
            w.appendDouble(idMade, us, made);
        }
        boolean fired = launches > launchesSeen;
        while (launchesSeen < launches) {
            launchesSeen++;
            w.appendMark(idMarks, us, "shot", "Launch " + launchesSeen, null);
        }
        if (!started || fired != lastFired) {
            w.appendBoolean(idFired, us, fired);
            lastFired = fired;
        }
    }

    /**
     * Live points: 20 per ball-caused TIP and 2 per ball in the up CELL; the referee's final assessment once made.
     */
    private double score(Hives hives, int hive, long now) {
        if (balls != null && balls.referee().assessed && Hives.owner(hive) == balls.ours) {
            return balls.referee().points();
        }
        return Referee.TIP_POINTS * hives.tipsBy(hive) + Referee.CELL_POINTS * hives.upCellCount(hive, now);
    }

    // ---- output

    /** The bytes written so far (a valid WPILOG at any frame boundary). */
    public byte[] bytes() {
        return w.toBytes();
    }

    /** Size so far, bytes. */
    public int size() {
        return w.size();
    }

    /** Writes the log to {@code file} (parent folders made); returns it. */
    public File write(File file) throws IOException {
        File parent = file.getAbsoluteFile().getParentFile();
        if (parent != null) {
            Files.createDirectories(parent.toPath());
        }
        Files.write(file.toPath(), bytes());
        System.out.println(audit.report());
        return file;
    }

    /** The last values written to an on-change entry. */
    private static final class Last {
        final double[] v;
        int n = -1;

        Last(int capacity) {
            v = new double[capacity];
        }

        /** True (and remembers {@code a[0, n)}) when it differs from the last values. */
        boolean changed(double[] a, int count) {
            boolean diff = count != n;
            for (int i = 0; i < count && !diff; i++) {
                diff = Double.doubleToRawLongBits(a[i]) != Double.doubleToRawLongBits(v[i]);
            }
            if (diff) {
                System.arraycopy(a, 0, v, 0, count);
                n = count;
            }
            return diff;
        }
    }
}
