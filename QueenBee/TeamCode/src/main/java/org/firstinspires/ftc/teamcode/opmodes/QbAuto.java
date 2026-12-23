package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareParts;
import org.firstinspires.ftc.teamcode.io.hardware.HubLogFiles;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceFile;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.telemetry.AutoDisplay;

/**
 * Queen Bee AUTO (AUTONOMY.md 6; AUTO-PLANNER.md): the production {@link Robot} on {@link RobotFactory#autoHooks} (the
 * element-aware planner, the task executor, and the AUTO drive step over the superstructure), run like
 * {@code QbTeleOp}. INIT: gamepad 1 X picks BLUE and B picks RED; D-pad up and down pick Mode 1 (the planner, the
 * default) or one of the Mode 2 task scripts (the fallback routes); the start pose of the pick seeds the localizer on
 * every change. START is refused on a FATAL health finding. The match rules {@code arch/MatchOpModeCompetitionTest}
 * locks stay here: in a {@link MatchLock#MATCH_LOCK} build {@code init()} turns on Kinetic competition mode first
 * (R704, README A13), and {@code stop()} never turns it off, because the AUTO-to-TeleOp transition is part of the match.
 * {@code loop()} calls {@code Kinetic.loop()} last.
 */
@Autonomous(name = "QB Auto", group = "Queen Bee", preselectTeleOp = "QB TeleOp")
public class QbAuto extends OpMode {
    private final Runner run = new Runner();

    @Override
    public void init() {
        if (MatchLock.MATCH_LOCK) {
            Kinetic.competitionMode(true);
        }
        KineticSetup.once();
        run.init(this);
    }

    @Override
    public void init_loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void start() {
        run.start();
    }

    @Override
    public void loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void stop() {
        // Never turns competition mode off: the AUTO-to-TeleOp transition is part of the match (R704).
        run.stop();
    }

    /** The AUTO shell's robot, log, worker, INIT picks, and screen (the {@link MatchSource}). */
    static final class Runner implements MatchSource {
        /** The practice rebuild's carry: one per app process. */
        private static final ShotSurfaceRebuild.Carry SHOT_CARRY = new ShotSurfaceRebuild.Carry();
        /** The Driver Station screen period (loops: about 5 Hz). */
        private static final int SCREEN_EVERY = 20;

        private MatchInputs.Phase phase = MatchInputs.Phase.INIT;
        private boolean started;
        private boolean stopRequested;
        private OpMode op;
        private HardwareParts parts;
        private Robot robot;
        private AutoRequestSource source;
        private InputLog log;
        private LogWriterThread logWriter;
        private Alliance alliance = Alliance.RED;
        private boolean refused;
        private final AutoDisplay display = new AutoDisplay();
        private int seededChoice = -1;
        private Alliance seededAlliance;
        private int loops;
        private final StringBuilder initText = new StringBuilder(512);
        private final StringBuilder runText = new StringBuilder(160);
        private final int[] alertIds = new int[Alerts.CAPACITY];

        void init(OpMode op) {
            this.op = op;
            op.telemetry.setAutoClear(false);
            parts = HardwareParts.create(op.hardwareMap, op.gamepad1, op.gamepad2, this);
            InputRecorder recorder = openLog();
            ComputeWorker worker = ComputeWorker.threaded(MonotonicClock.INSTANCE);
            RobotHooks base = RobotFactory.robotBase(recorder,
                    asset -> op.hardwareMap.appContext.getAssets().open(ShotSurfaceFile.ASSET_DIR + "/" + asset), worker,
                    SHOT_CARRY);
            KineticPortLive kinetic = new KineticPortLive(false);
            robot = RobotFactory.auto(parts, MonotonicClock.INSTANCE, kinetic, base);
            source = (AutoRequestSource) robot.hooks().requests; // the INIT picks
            KineticSetup.autoControls("QB Auto");
            if (log != null) {
                log.attachAlerts(robot.alerts());
                log.view().setWorld(robot.hooks().world.view()); // AScope/Field/Tracks (AUTONOMY.md 14)
            }
            worker.start();
            show();
        }

        void loop() {
            if (phase == MatchInputs.Phase.INIT) {
                if (op.gamepad1.x) {
                    alliance = Alliance.BLUE;
                } else if (op.gamepad1.b) {
                    alliance = Alliance.RED;
                }
                if (seededChoice != source.choice() || seededAlliance != alliance) {
                    seed();
                }
            }
            robot.update();
            display.update(source);
            if (++loops % SCREEN_EVERY == 0) {
                show();
            }
        }

        void start() {
            refused = parts.health().hasFatal();
            if (!refused) {
                phase = MatchInputs.Phase.RUNNING;
                started = true;
            }
        }

        void stop() {
            stopRequested = true;
            phase = MatchInputs.Phase.STOPPED;
            if (robot != null) {
                robot.update(); // one STOPPED loop: every IO gets its safe output
                robot.stop();
            }
            if (log != null) {
                log.stop();
                try {
                    logWriter.awaitStop(200L);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            }
        }

        /** The pick's start pose into the localizer (on a change only: a re-seed every loop would block the gyro zero). */
        private void seed() {
            seededChoice = source.choice();
            seededAlliance = alliance;
            Pose2 red = TaskScripts.startPoseIn(source.choiceScript());
            Pose2 p = alliance.fromRed(red, FieldPoints.SIZE_IN);
            robot.seedPose(FieldFrames.toMeters(p.x), FieldFrames.toMeters(p.y), p.heading);
            display.route(source.choiceScript(), source.choiceTitle(), alliance, p);
        }

        private InputRecorder openLog() {
            HubLogFiles.Opened o = HubLogFiles.open(MatchInputs.Kind.AUTO, "QB Auto");
            if (o == null) {
                log = null;
                logWriter = null;
                return InputRecorder.NONE;
            }
            log = o.log;
            logWriter = o.writer;
            return log;
        }

        /** The Driver Station screen (INIT: the picks and the health lines; RUNNING: the task and the plan). */
        private void show() {
            op.telemetry.clearAll();
            if (refused) {
                op.telemetry.addLine("START refused: fix the FATAL finding, then restart the OpMode");
            }
            if (phase == MatchInputs.Phase.INIT) {
                op.telemetry.addLine("Alliance " + alliance + " (X blue, B red)");
                op.telemetry.addLine(source.choiceTitle() + " (D-pad up/down)");
                initText.setLength(0);
                robot.initLines(initText);
                op.telemetry.addLine(initText.toString());
                HealthReport h = parts.health();
                for (int i = 0; i < h.size(); i++) {
                    op.telemetry.addLine(h.get(i).line());
                }
            } else {
                // a reused builder, 5 Hz, as the TeleOp screen
                runText.setLength(0);
                runText.append("t ").append((int) (source.matchTimeS() * 10.0) / 10.0)
                        .append("  ").append(source.executor().current().kind.name())
                        .append(' ').append(source.executor().status().name())
                        .append("\nplans ").append(source.director().plansUsed)
                        .append("  fallbacks ").append(source.director().fallbacksUsed);
                Alerts a = robot.alerts();
                if (a.activeSorted(alertIds) > 0) {
                    runText.append('\n').append(a.name(alertIds[0]));
                }
                op.telemetry.addLine(runText.toString());
            }
            op.telemetry.update();
        }

        @Override
        public MatchInputs.Phase phase() {
            return phase;
        }

        @Override
        public boolean started() {
            return started;
        }

        @Override
        public boolean stopRequested() {
            return stopRequested;
        }

        @Override
        public MatchInputs.Kind kind() {
            return MatchInputs.Kind.AUTO;
        }

        @Override
        public Alliance alliance() {
            return alliance;
        }
    }
}
