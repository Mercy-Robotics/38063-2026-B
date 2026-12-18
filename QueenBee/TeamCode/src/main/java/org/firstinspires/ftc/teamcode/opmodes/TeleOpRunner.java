package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareParts;
import org.firstinspires.ftc.teamcode.io.hardware.HubLogFiles;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.logging.PoseSource;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceFile;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.telemetry.DsScreen;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;

/**
 * What the TeleOp shells ({@code QbTeleOp}, {@code QbManualTeleOp}) delegate to (M5-PLAN.md 7 step 3): builds the
 * {@link HardwareParts}, the {@link KineticPortLive} (the shell calls {@code Kinetic.loop()} last itself), and the
 * production {@link Robot} ({@link RobotFactory#teleop}); it is the {@link MatchSource} (INIT until START, RUNNING, then
 * STOPPED), shows the health findings and the INIT lines, refuses START on a FATAL finding (the robot stays in INIT, so
 * nothing moves), declares the Kinetic controller labels at INIT and on a mode change, and writes the Driver Station
 * screen ({@link DsScreen}, 5 Hz). The match rules (competition mode, {@code Kinetic.loop()} last) stay in the shells,
 * where {@code arch/MatchOpModeCompetitionTest} reads them.
 * <p>
 * M5 review fixes: the robot runs on {@link RobotFactory#robotBase}: the match log ({@link InputLog} on its writer thread,
 * one file per OpMode under {@link LogWriterThread#ROBOT_LOG_DIR}, opened by {@link HubLogFiles} with the viewer
 * entries, the pose belief, and the predicted arc (docs/SIM-VIEW.md 6); no SD card means no log, never a crash), the committed
 * shot surfaces from {@code assets/queenbee/}, the threaded practice-rebuild worker (started at INIT, stopped by
 * {@code Robot.stop}), and the process-wide rebuild carry. The INIT screen adds {@code Robot.initLines} (the Pinpoint,
 * IMU, tilt, start-assert, and shot-surface lines), and line 6 shows the most severe active robot alert.
 */
final class TeleOpRunner implements MatchSource {
    /** The practice rebuild's carry: one per app process, so the next INIT resumes a rebuild (ShotSurfaceRebuild). */
    private static final ShotSurfaceRebuild.Carry SHOT_CARRY = new ShotSurfaceRebuild.Carry();

    private final Bindings.OpMode kind;
    private final String name;
    private MatchInputs.Phase phase = MatchInputs.Phase.INIT;
    private boolean started;
    private boolean stopRequested;
    private OpMode op;
    private HardwareParts parts;
    private Robot robot;
    private TeleOpProgram program;
    private DsScreen screen;
    private boolean refused;
    private InputLog log;
    private LogWriterThread logWriter;
    private final StringBuilder initText = new StringBuilder(512);
    private final StringBuilder alertText = new StringBuilder(96);
    private final int[] alertIds = new int[Alerts.CAPACITY];

    TeleOpRunner(Bindings.OpMode kind, String name) {
        this.kind = kind;
        this.name = name;
    }

    /** INIT: the parts, the robot, the INIT screen. Never throws into the SDK (a missing device is a finding). */
    void init(OpMode op) {
        this.op = op;
        op.telemetry.setAutoClear(false);
        parts = HardwareParts.create(op.hardwareMap, op.gamepad1, op.gamepad2, this);
        InputRecorder recorder = openLog();
        ComputeWorker worker = ComputeWorker.threaded(MonotonicClock.INSTANCE);
        RobotHooks base = RobotFactory.robotBase(recorder,
                asset -> op.hardwareMap.appContext.getAssets().open(ShotSurfaceFile.ASSET_DIR + "/" + asset), worker,
                SHOT_CARRY);
        robot = RobotFactory.teleop(parts, MonotonicClock.INSTANCE, new KineticPortLive(false), kind, base);
        if (log != null) {
            log.attachAlerts(robot.alerts());
            log.setPoseSource(poseOf(robot.state())); // /Field/Robot and AScope/Field/Robot
            log.setPredictedArc(robot.shotStep().solver().arc); // AScope/Field/Shots/Predicted
            log.view().setWorld(robot.hooks().world.view()); // AScope/Field/Tracks (AUTONOMY.md 14)
            if (robot.hooks().requests instanceof AutonomousTeleOp) { // AScope/Field/Path/Active
                log.view().setPath(pathOf(((AutonomousTeleOp) robot.hooks().requests).nav().path()));
            }
        }
        worker.start();
        program = robot.teleop();
        screen = new DsScreen(robot.tuningShadow());
        screen.setGyro(robot.localization().gyroGuard());
        screen.setAlert(alertText);
        KineticSetup.controls(name, program.labels());
        show(true);
    }

    /** One loop (INIT and RUNNING): the robot's 17 steps, then the labels and the screen. */
    void loop() {
        robot.update();
        newestAlert();
        screen.setSurface(robot.shotStep().surfaceState().name()); // the shot surface line (an enum name: no allocation)
        KineticSetup.controls(name, program.labels());
        show(screen.update(program, robot.inputs(), robot.state(), robot.loopContext()));
    }

    /** START: refused on a FATAL Robot Check finding (ARCHITECTURE.md 12): the phase stays INIT. */
    void start() {
        refused = !program.startAllowed(parts.health());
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
            log.stop(); // the writer drains, syncs, and closes on its own thread
            try {
                logWriter.awaitStop(200L);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    /**
     * The match log for this OpMode ({@code qb-<date>-<time>-teleop.wpilog}, {@link HubLogFiles}), or
     * {@link InputRecorder#NONE} when the file cannot be made (no SD card).
     */
    private InputRecorder openLog() {
        HubLogFiles.Opened o = HubLogFiles.open(MatchInputs.Kind.TELEOP, name);
        if (o == null) {
            log = null;
            logWriter = null;
            return InputRecorder.NONE;
        }
        log = o.log;
        logWriter = o.writer;
        return log;
    }

    /** {@code /Field/Robot} from the robot's state (the wiring's adapter; {@code logging} cannot import RobotState). */
    private static PoseSource poseOf(RobotState s) {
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

    /** The autonomy's active path as the view's source ({@code logging} cannot import {@code nav}). Live reads. */
    private static AScopeView.PathSource pathOf(PathResult p) {
        return new AScopeView.PathSource() {
            @Override
            public boolean pathValid() {
                return p.valid;
            }

            @Override
            public long pathSeq() {
                return p.seq;
            }

            @Override
            public int pathSegments() {
                return p.segmentCount;
            }

            @Override
            public double pathX(int i) {
                return p.pointX[i];
            }

            @Override
            public double pathY(int i) {
                return p.pointY[i];
            }
        };
    }

    /** Line 6: the most severe active robot alert (reused builder; no allocation). */
    private void newestAlert() {
        alertText.setLength(0);
        Alerts a = robot.alerts();
        int n = a.activeSorted(alertIds);
        if (n > 0) {
            alertText.append(a.name(alertIds[0]));
        }
    }

    private void show(boolean rebuilt) {
        if (!rebuilt) {
            return;
        }
        op.telemetry.clearAll();
        if (refused) {
            op.telemetry.addLine("START refused: fix the FATAL finding, then restart the OpMode");
        }
        op.telemetry.addLine(screen.text().toString());
        if (phase == MatchInputs.Phase.INIT) {
            initText.setLength(0);
            robot.initLines(initText); // the Pinpoint, IMU, tilt, start-assert, and shot-surface lines
            op.telemetry.addLine(initText.toString());
            HealthReport h = parts.health();
            for (int i = 0; i < h.size(); i++) {
                op.telemetry.addLine(h.get(i).line());
            }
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
        return MatchInputs.Kind.TELEOP;
    }

    @Override
    public Alliance alliance() {
        return program != null ? program.intent().alliance() : Alliance.RED;
    }
}
