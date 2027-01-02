package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareParts;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.firstinspires.ftc.teamcode.io.hardware.HubLogFiles;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceFile;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.superstructure.TurretZero;
import org.firstinspires.ftc.teamcode.world.HiveCarry;

/**
 * What the match OpModes share: the hardware, the robot, the match log, the phase, and the Driver Station lines. START
 * is refused on a FATAL health finding: the robot stays in INIT, so nothing moves. The competition-mode rules stay in the
 * OpModes, where a test reads them.
 */
abstract class RobotRunner implements MatchSource {
    /** AUTO's turret zero, kept for the TeleOp that follows in the same app process. */
    private static final TurretZero.Carry TURRET_CARRY = new TurretZero.Carry();
    private static final HiveCarry HIVE_CARRY = new HiveCarry();
    /** The alliance picked in AUTO INIT, for the TeleOp that follows. */
    static final AllianceCarry ALLIANCE_CARRY = new AllianceCarry();

    static final class AllianceCarry {
        /** An older pick is another match's (s): longer than one match, so a restarted TeleOp keeps it. */
        static final double MAX_AGE_S = 600.0;
        /** Null: nobody picked one. */
        Alliance picked;
        long pickedNs;

        void pick(Alliance a) {
            picked = a;
            pickedNs = MonotonicClock.INSTANCE.nowNs();
        }

        /** The pick, or null with none or an old one. */
        Alliance current() {
            return (MonotonicClock.INSTANCE.nowNs() - pickedNs) * 1e-9 <= MAX_AGE_S ? picked : null;
        }

        /** QB Auto's INIT, every loop: X is BLUE, B is RED, and a press is a pick. */
        Alliance initLoop(boolean x, boolean b, Alliance current) {
            Alliance a = x ? Alliance.BLUE : b ? Alliance.RED : current;
            if (x || b) {
                pick(a);
            }
            return a;
        }

        /** QB Auto, every loop. The age counts from AUTO's last loop, so a long INIT wait cannot drop the pick. */
        Alliance autoLoop(boolean inInit, boolean x, boolean b, Alliance current) {
            Alliance a = inInit ? initLoop(x, b, current) : current;
            if (picked != null) {
                pick(picked);
            }
            return a;
        }
    }

    private final MatchInputs.Kind kind;
    final String name;
    private final ShotSurfaceRebuild.Carry shotCarry;
    private MatchInputs.Phase phase = MatchInputs.Phase.INIT;
    private boolean started;
    private boolean stopRequested;
    private boolean refused;
    OpMode op;
    HardwareParts parts;
    Robot robot;
    /** Null when the log file cannot be made (no SD card). */
    InputLog log;
    private LogWriterThread logWriter;
    private final StringBuilder initText = new StringBuilder(512);
    private final int[] alertIds = new int[Alerts.CAPACITY];

    /** {@code shotCarry}: one per app process, so the next INIT resumes a practice surface rebuild. */
    RobotRunner(MatchInputs.Kind kind, String name, ShotSurfaceRebuild.Carry shotCarry) {
        this.kind = kind;
        this.name = name;
        this.shotCarry = shotCarry;
    }

    abstract Robot build(RobotHooks base);

    void init(OpMode op) {
        this.op = op;
        op.telemetry.setAutoClear(false);
        parts = HardwareParts.create(op.hardwareMap, op.gamepad1, op.gamepad2, this);
        HubLogFiles.Opened opened = HubLogFiles.open(kind, name);
        if (opened != null) {
            log = opened.log;
            logWriter = opened.writer;
        }
        ComputeWorker worker = ComputeWorker.threaded(MonotonicClock.INSTANCE);
        robot = build(RobotFactory.robotBase(log != null ? log : InputRecorder.NONE,
                asset -> op.hardwareMap.appContext.getAssets().open(ShotSurfaceFile.ASSET_DIR + "/" + asset), worker,
                shotCarry));
        robot.turretCarry(TURRET_CARRY);
        robot.hiveCarry(HIVE_CARRY);
        if (log != null) {
            log.attachAlerts(robot.alerts());
            log.view().setWorld(robot.hooks().world.view());
        }
        worker.start();
    }

    boolean startAllowed() {
        return parts.health().startAllowed();
    }

    void start() {
        refused = !startAllowed();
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

    /** Clears the screen, then the START refusal when there is one. */
    final void beginScreen() {
        op.telemetry.clearAll();
        if (refused) {
            op.telemetry.addLine("START refused: fix the FATAL finding, then restart the OpMode");
        }
    }

    /** The robot's INIT lines and the health findings. */
    final void healthLines() {
        initText.setLength(0);
        robot.initLines(initText);
        initText.append('\n');
        parts.health().initLines(initText);
        op.telemetry.addLine(initText.toString());
    }

    /** The most severe active alert's name, or null. */
    final String topAlert() {
        Alerts a = robot.alerts();
        return a.activeSorted(alertIds) > 0 ? a.name(alertIds[0]) : null;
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
        return kind;
    }
}
