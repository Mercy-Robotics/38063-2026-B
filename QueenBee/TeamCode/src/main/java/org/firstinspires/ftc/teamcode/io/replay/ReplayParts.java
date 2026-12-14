package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TimingInputs;
import org.firstinspires.ftc.teamcode.io.TuningInputs;
import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.logging.LogSchema;

/**
 * The replay world (ARCHITECTURE.md 6.3 and 15, M1-PLAN.md 6.1): one log-backed IO per interface, each named for its IO
 * ({@code TurretIOReplay} for {@code TurretIO}), all reading the current loop of one {@link ReplayLog}; outputs are
 * recorded, never sent; the replay {@link #clock()} returns the logged clock reading of the current loop, so
 * {@code DtGuard} rebuilds the same {@code LoopContext}.
 * <p>
 * Driving it: {@link #advance()} moves to the next loop (false at the end of the valid part of the log, see
 * {@link ReplayLog#validity()}), then one {@code Robot.update()} runs that loop. The inputs that are not an IO (timing,
 * tuning, worker) come from the log through {@link #readExtras} ({@link #replaysExtras()} is true, so {@code Robot}
 * applies the logged tuning changes instead of diffing); {@link #fillLoggedInputs(Inputs)} and
 * {@link #fillLoggedOutputs(Outputs)} give a whole logged loop for comparisons.
 * <p>
 * Slow writes go to a queue whose executor does nothing (recorded by the queue as the last write, never sent).
 */
public final class ReplayParts implements Parts {
    private final ReplayLog log;
    private final LogSchema schema;
    private int cursor = -1;

    private final TxCounter tx = new TxCounter();
    private final Faults faults = new Faults();
    private final HealthReport health = new HealthReport();
    private final SlowWriteQueue slowWrites = new SlowWriteQueue(tx, (kind, device, arg, value) -> { });

    private final LogRecord scratch = new LogRecord();
    private final LoopContext loggedCtx = new LoopContext();
    private final LogRecord[] recorded;
    private final boolean[] recordedThisLoop;
    private final Clock clock = this::loggedNowNs;

    private final HubIOReplay hub;
    private final DriveIOReplay drive;
    private final OdometryIOReplay odometry;
    private final ImuIOReplay imu;
    private final TurretIOReplay turret;
    private final ShooterIOReplay shooter;
    private final LiftIOReplay lift;
    private final IndexerIOReplay indexer;
    private final IntakeIOReplay intake;
    private final ShovelIOReplay shovel;
    private final WallSensorIOReplay walls;
    private final LimelightIOReplay limelight;
    private final WebcamIOReplay webcam;
    private final LedIOReplay led;
    private final GamepadIOReplay gamepads;
    private final MatchIOReplay match;

    public ReplayParts(ReplayLog log) {
        this.log = log;
        this.schema = log.schema();
        recorded = new LogRecord[schema.outputGroups()];
        recordedThisLoop = new boolean[schema.outputGroups()];
        for (int g = 0; g < recorded.length; g++) {
            recorded[g] = new LogRecord();
        }
        hub = new HubIOReplay(this);
        drive = new DriveIOReplay(this);
        odometry = new OdometryIOReplay(this);
        imu = new ImuIOReplay(this);
        turret = new TurretIOReplay(this);
        shooter = new ShooterIOReplay(this);
        lift = new LiftIOReplay(this);
        indexer = new IndexerIOReplay(this);
        intake = new IntakeIOReplay(this);
        shovel = new ShovelIOReplay(this);
        walls = new WallSensorIOReplay(this);
        limelight = new LimelightIOReplay(this);
        webcam = new WebcamIOReplay(this);
        led = new LedIOReplay(this);
        gamepads = new GamepadIOReplay(this);
        match = new MatchIOReplay(this);
    }

    public ReplayLog log() {
        return log;
    }

    public LogSchema schema() {
        return schema;
    }

    // ------------------------------------------------------------------------------------------------ the cursor

    /** Moves to the next loop; false when the valid part of the log is used up (the end, or the loop before a gap). */
    public boolean advance() {
        if (cursor + 1 >= log.validLoops()) {
            cursor = log.validLoops();
            return false;
        }
        cursor++;
        for (int g = 0; g < recordedThisLoop.length; g++) {
            recordedThisLoop[g] = false;
        }
        byte[] ctx = log.loopContext(cursor);
        scratch.load(ctx, 0, ctx.length);
        loggedCtx.read(scratch);
        return true;
    }

    /** The current loop's position in the log (0 for the first loop). */
    public int cursor() {
        return cursor;
    }

    /** The current loop's logged index. */
    public long loopIndex() {
        return log.loopIndex(cursor);
    }

    /** Empty while the whole log replays, else "replay not valid after loop N". */
    public String validity() {
        return log.validity();
    }

    /** The replay clock: the logged clock reading of the current loop. */
    public Clock clock() {
        return clock;
    }

    /** The current loop's logged {@code LoopContext} (read only). */
    public LoopContext loggedContext() {
        return loggedCtx;
    }

    private long loggedNowNs() {
        return loggedCtx.nowNs;
    }

    // ------------------------------------------------------------------------------------------------ logged data

    /** The current loop's logged record of input group {@code g} (null if never logged). */
    byte[] currentInput(int g) {
        return g < 0 || cursor < 0 || cursor >= log.loops() ? null : log.input(cursor, g);
    }

    /** The current loop's logged record of output group {@code g} (null if never logged). */
    public byte[] loggedOutput(int g) {
        return g < 0 || cursor < 0 || cursor >= log.loops() ? null : log.output(cursor, g);
    }

    void outputRecorded(int g, LogRecord out) {
        if (g < 0) {
            return;
        }
        LogRecord r = recorded[g];
        r.load(out.bytes(), 0, out.length());
        recordedThisLoop[g] = true;
    }

    /** What the replayed code gave output group {@code g} this loop (null when its IO was not called this loop). */
    public LogRecord replayedOutput(int g) {
        if (g < 0 || !recordedThisLoop[g]) {
            return null;
        }
        recorded[g].rewind();
        return recorded[g];
    }

    /** Fills the inputs that are not an IO (timing, tuning, worker) from the current loop. */
    public void fillLoggedNonIo(Inputs in) {
        fillInputGroup(in, schema.inputGroupIndex("Timing"));
        fillInputGroup(in, schema.inputGroupIndex("Tuning"));
        fillInputGroup(in, schema.inputGroupIndex("Worker"));
    }

    /** Fills every input group from the current loop (groups never logged are left as they are). */
    public void fillLoggedInputs(Inputs in) {
        for (int g = 0; g < schema.inputGroups(); g++) {
            fillInputGroup(in, g);
        }
    }

    /** Fills every output group from the current loop's logged outputs. */
    public void fillLoggedOutputs(Outputs out) {
        for (int g = 0; g < schema.outputGroups(); g++) {
            byte[] b = loggedOutput(g);
            if (b != null) {
                scratch.load(b, 0, b.length);
                schema.readOutput(g, out, scratch);
            }
        }
    }

    private void fillInputGroup(Inputs in, int g) {
        byte[] b = currentInput(g);
        if (b != null) {
            scratch.load(b, 0, b.length);
            schema.readInput(g, in, scratch);
        }
    }

    // ------------------------------------------------------------------------------------------------ Parts

    @Override
    public HubIO hub() {
        return hub;
    }

    @Override
    public DriveIO drive() {
        return drive;
    }

    @Override
    public OdometryIO odometry() {
        return odometry;
    }

    @Override
    public ImuIO imu() {
        return imu;
    }

    @Override
    public TurretIO turret() {
        return turret;
    }

    @Override
    public ShooterIO shooter() {
        return shooter;
    }

    @Override
    public LiftIO lift() {
        return lift;
    }

    @Override
    public IndexerIO indexer() {
        return indexer;
    }

    @Override
    public IntakeIO intake() {
        return intake;
    }

    @Override
    public ShovelIO shovel() {
        return shovel;
    }

    @Override
    public WallSensorIO walls() {
        return walls;
    }

    @Override
    public LimelightIO limelight() {
        return limelight;
    }

    @Override
    public WebcamIO webcam() {
        return webcam;
    }

    @Override
    public LedIO led() {
        return led;
    }

    @Override
    public GamepadIO gamepads() {
        return gamepads;
    }

    @Override
    public MatchIO match() {
        return match;
    }

    /** Replay takes timing, tuning, and worker inputs from the log (ARCHITECTURE.md 15): {@code Robot} reads them here. */
    @Override
    public boolean replaysExtras() {
        return true;
    }

    @Override
    public void readExtras(TimingInputs timing, TuningInputs tuning, WorkerInputs worker) {
        LogRecord r = loggedRecord(schema.inputGroupIndex("Timing"));
        if (r != null) {
            timing.read(r);
        }
        r = loggedRecord(schema.inputGroupIndex("Tuning"));
        if (r != null) {
            tuning.read(r);
        }
        r = loggedRecord(schema.inputGroupIndex("Worker"));
        if (r != null) {
            worker.read(r);
        }
    }

    private LogRecord loggedRecord(int g) {
        byte[] b = currentInput(g);
        if (b == null) {
            return null;
        }
        scratch.load(b, 0, b.length);
        return scratch;
    }

    @Override
    public SlowWriteQueue slowWrites() {
        return slowWrites;
    }

    @Override
    public TxCounter tx() {
        return tx;
    }

    @Override
    public Faults faults() {
        return faults;
    }

    @Override
    public HealthReport health() {
        return health;
    }

    /** Every log-backed IO, in input group order of the 16 IOs (tests and the harness). */
    public LogBackedIO[] all() {
        return new LogBackedIO[] {hub, drive, odometry, imu, turret, shooter, lift, indexer, intake, shovel, walls,
            limelight, webcam, led, gamepads, match};
    }
}
