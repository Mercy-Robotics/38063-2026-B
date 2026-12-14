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
 * The M1 golden log {@code g00-m1-square.wpilog} (M1-PLAN.md 6.2, G1), made by {@link MatchRunner} with a fixed seed in
 * CHARGED timing: {@value #INIT_LOOPS} loops of INIT (2 s), START, the 1.2 m square driven by {@link SquareRoute}, one
 * tuning change mid-run (the leg settle time, at loop {@value #TUNING_LOOP}), then {@value #STOP_LOOPS} loops of STOPPED.
 * The log is a SIM log, so it carries {@code /Field/Truth} (the sim's true pose, from {@link MatchRunner#truthSink}).
 * <p>
 * Replay rebuilds the same robot with {@link #hooks}: the route object is the only thing not in the log (it is code).
 * The start pose ({@code MatchRunner} seeds it) is a logged input ({@code MatchInputs.seed*}), so replay needs no setup
 * hook. No wall clock anywhere, so the same code makes the same bytes ({@code DeterminismTest}). {@code QbTuning} is
 * restored after the run.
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
        return new SimWorld.Options().seed(G00_SEED).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0);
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

    private static void loop(MatchRunner r, LogWriterThread writer, Pacer pacer) {
        r.loop();
        writer.pump();
        pacer.between(r.loopCount());
    }

    /** {@code /Field/Robot} from the robot's state (the wiring's adapter; {@code logging} cannot import RobotState). */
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
