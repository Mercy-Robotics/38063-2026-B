package org.firstinspires.ftc.teamcode.sim;

import java.io.ByteArrayOutputStream;
import java.io.IOException;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.ByteRing;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.logging.PoseSource;

/**
 * The golden log {@code g00-m1-square.wpilog}: fixed seed, CHARGED timing, INIT, START, the 1.2 m square, one
 * mid-run tuning change, then STOPPED. Uses {@link IoCostTable#middleCase()} so {@code data/fieldlab.json} never
 * changes it; no wall clock, so the bytes are deterministic.
 */
public final class GoldenRuns {
    /** The golden's seed (the team number). */
    public static final long G00_SEED = 38063L;
    /** INIT loops before START (2 s at 20 ms). */
    public static final int INIT_LOOPS = 100;
    /** The loop (0-based, counted from the first INIT loop) before which the tuning change is made. */
    public static final int TUNING_LOOP = 300;
    /** The changed value: {@code QbTuning.DrivePath.LEG_SETTLE_S} from its default to this. */
    public static final double TUNED_SETTLE_S = 0.12;
    /** RUNNING loops at most (the square takes about 600 at 20 ms). */
    public static final int MAX_RUN_LOOPS = 1500;
    /** STOPPED loops at the end. */
    public static final int STOP_LOOPS = 10;
    /** The log's mode name. */
    public static final String MODE = "g00-m1-square";

    private GoldenRuns() {
    }

    /** What a golden run made. */
    public static final class Run {
        public byte[] wpilog;
        public long loops;
        public boolean squareDone;
        public final double[] endTruth = new double[3];
        public final String[] legEnds = new String[4];
        public long framesDropped;
        public String summary;
    }

    /** Called between loops (a test-only wall-clock sleep; it must change nothing). */
    public interface Pacer {
        void between(long loop);
    }

    /** No pacing. */
    public static final Pacer NONE = loop -> {
    };

    /** The robot hooks of {@code g00}: the square route as the drive step, and {@code recorder}. */
    public static RobotHooks hooks(KineticPort kinetic, InputRecorder recorder) {
        return new RobotHooks(null, new SquareRoute(kinetic), recorder);
    }

    /** The world options of {@code g00}. */
    public static SimWorld.Options options() {
        // Nominal plants: the golden pins the robot's log, not the draws.
        return new SimWorld.Options().seed(G00_SEED).nominal().start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0)
                .costTable(IoCostTable.middleCase());
    }

    /** The log header of {@code g00} (no build hash, so the bytes do not depend on the commit). */
    public static LogMetadata metadata() {
        return LogMetadata.builder().buildHash("golden").world(LogMetadata.World.SIM).mode(MODE).timing("CHARGED")
                .seed(G00_SEED).build();
    }

    /** Makes {@code g00} and returns its bytes. */
    public static Run g00() {
        return g00(NONE);
    }

    /** Makes {@code g00} with {@code pacer} between loops. */
    public static Run g00(Pacer pacer) {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            return make(pacer);
        } finally {
            saved.restore();
        }
    }

    private static Run make(Pacer pacer) {
        LogSchema schema = LogSchema.standard(LogMetadata.World.SIM);
        LogMetadata meta = metadata();
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        ByteRing ring = new ByteRing(schema.ringBytes());
        LogWriterThread writer = new LogWriterThread(ring, new MemorySink(file), null, () -> 0L,
                LogWriterThread.DEFAULT_SYNC_PERIOD_S);
        InputLog log = new InputLog(schema, meta, ring, writer, null);
        log.open();

        SimKineticPort kinetic = new SimKineticPort();
        RobotHooks hooks = hooks(kinetic, log);
        SquareRoute route = (SquareRoute) hooks.drive;
        MatchRunner r = new MatchRunner(options(), SimTiming.Mode.CHARGED, kinetic, hooks);
        log.attachAlerts(r.robot.alerts());
        log.setPoseSource(poseOf(r.robot.state()));
        log.setPredictedArc(r.robot.shotStep().solver().arc); // as the robot's wiring (TeleOpRunner)
        r.truthSink((nowNs, x, y, h, vx, vy, w) -> log.recordTruth(x, y, h));
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);

        for (int i = 0; i < INIT_LOOPS; i++) {
            loop(r, writer, pacer);
        }
        r.phase(MatchInputs.Phase.RUNNING);
        int run = 0;
        while (!route.done() && run < MAX_RUN_LOOPS) {
            if (r.loopCount() == TUNING_LOOP) {
                QbTuning.DrivePath.LEG_SETTLE_S = TUNED_SETTLE_S;
                TuningShadow.bump();
            }
            loop(r, writer, pacer);
            run++;
        }
        r.phase(MatchInputs.Phase.STOPPED);
        for (int i = 0; i < STOP_LOOPS; i++) {
            loop(r, writer, pacer);
        }
        r.robot.stop();
        log.stop();
        writer.pump();

        Run out = new Run();
        out.wpilog = file.toByteArray();
        out.loops = r.loopCount();
        out.squareDone = route.done();
        out.endTruth[0] = r.world.chassis.xM;
        out.endTruth[1] = r.world.chassis.yM;
        out.endTruth[2] = r.world.chassis.headingRad;
        for (int k = 0; k < 4; k++) {
            out.legEnds[k] = String.valueOf(route.end(k));
        }
        out.framesDropped = log.framesDropped();
        out.summary = r.summary("pedro");
        return out;
    }

    // ---- the localization golden

    /**
     * {@code g01-m3-loc}: the L route in AUTO with tags and blockers, plus a red HIVE TIP, a 0.4 m Pinpoint slip
     * (refused as JUMP, then recovered), gated wall readings, and a front-wall contact anchor.
     */
    public static final String LOC_MODE = "g01-m3-loc";
    public static final long LOC_SEED = 38064L;
    /** AUTO seconds after START. */
    public static final double LOC_RUN_S = 14.0;
    /** The slip (mm) that makes the tag poses disagree by more than the estimator's jump gate. */
    public static final double LOC_JUMP_MM = 400.0;

    /** Straight leg, then toward the red wall until the front bumper meets it (the anchor). */
    public static double[][] locRoute() {
        double[][] p = LocScenarios.lShape();
        p[2][1] = FieldBlockers.ROBOT_SIDE_M / 2.0 + 0.005;
        return p;
    }

    /** The world options of {@code g01} (the start pose comes from the route). */
    public static SimWorld.Options locOptions() {
        return new SimWorld.Options().seed(LOC_SEED).nominal().costTable(IoCostTable.middleCase());
    }

    /** The log header of {@code g01}. */
    public static LogMetadata locMetadata() {
        return LogMetadata.builder().buildHash("golden").world(LogMetadata.World.SIM).mode(LOC_MODE)
                .timing("CHARGED").seed(LOC_SEED).build();
    }

    /** Makes {@code g01} and returns its bytes ({@code QbTuning} restored after). */
    public static Run loc() {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            return makeLoc();
        } finally {
            saved.restore();
        }
    }

    private static Run makeLoc() {
        LogSchema schema = LogSchema.standard(LogMetadata.World.SIM);
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        ByteRing ring = new ByteRing(schema.ringBytes());
        LogWriterThread writer = new LogWriterThread(ring, new MemorySink(file), null, () -> 0L,
                LogWriterThread.DEFAULT_SYNC_PERIOD_S);
        InputLog log = new InputLog(schema, locMetadata(), ring, writer, null);
        log.open();

        SimKineticPort kinetic = new SimKineticPort();
        LocScenarios.LocRun run = LocScenarios.locRoute(locOptions(), locRoute(), false, kinetic, SimTiming.Mode.CHARGED,
                log);
        MatchRunner r = run.runner;
        SimWorld w = r.world;
        log.attachAlerts(r.robot.alerts());
        log.setPoseSource(poseOf(r.robot.state()));
        log.setPredictedArc(r.robot.shotStep().solver().arc);
        r.truthSink((nowNs, x, y, h, vx, vy, om) -> log.recordTruth(x, y, h));

        for (int i = 0; i < LocScenarios.INIT_LOOPS; i++) {
            loop(r, writer, NONE);
        }
        double start = w.nowS();
        w.hives.tip(HivePlant.RED, (long) ((start + 1.0) * 1e9));
        w.at(start + 3.0, () -> w.pinpoint.injectSlip(LOC_JUMP_MM, 0.0, 0.0));
        r.phase(MatchInputs.Phase.RUNNING);
        while (w.nowS() < start + LOC_RUN_S) {
            loop(r, writer, NONE);
        }
        r.phase(MatchInputs.Phase.STOPPED);
        for (int i = 0; i < STOP_LOOPS; i++) {
            loop(r, writer, NONE);
        }
        r.robot.stop();
        log.stop();
        writer.pump();

        Run out = new Run();
        out.wpilog = file.toByteArray();
        out.loops = r.loopCount();
        out.squareDone = run.route.done();
        out.endTruth[0] = w.chassis.xM;
        out.endTruth[1] = w.chassis.yM;
        out.endTruth[2] = w.chassis.headingRad;
        out.framesDropped = log.framesDropped();
        out.summary = r.summary("pedro");
        return out;
    }

    private static void loop(MatchRunner r, LogWriterThread writer, Pacer pacer) {
        r.loop();
        writer.pump();
        pacer.between(r.loopCount());
    }

    /** {@code /Field/Robot} from the robot state ({@code logging} cannot import RobotState). */
    public static PoseSource poseOf(RobotState s) {
        return new PoseSource() {
            @Override
            public boolean poseValid() {
                return s.poseValid;
            }

            @Override
            public double poseXM() {
                return s.xM;
            }

            @Override
            public double poseYM() {
                return s.yM;
            }

            @Override
            public double poseHeadingRad() {
                return s.headingRad;
            }
        };
    }

    /** A sink into memory (no sync). */
    static final class MemorySink implements LogWriterThread.Sink {
        private final ByteArrayOutputStream out;

        MemorySink(ByteArrayOutputStream out) {
            this.out = out;
        }

        @Override
        public void write(byte[] b, int off, int n) throws IOException {
            out.write(b, off, n);
        }

        @Override
        public void sync() {
        }

        @Override
        public void close() {
        }
    }
}
