package org.firstinspires.ftc.teamcode.io.replay;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.DriveInputs;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;
import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LedInputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;
import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LiftOutputs;
import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;
import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TimingInputs;
import org.firstinspires.ftc.teamcode.io.TuningInputs;
import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;
import org.firstinspires.ftc.teamcode.io.RearWebcamIO;
import org.firstinspires.ftc.teamcode.io.RearWebcamInputs;
import org.firstinspires.ftc.teamcode.io.RearWebcamOutputs;
import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.logging.LogSchema;

/**
 * The replay world: every IO reads the current loop of one {@link ReplayLog}, records its outputs for comparison, and
 * sends nothing. {@link #clock()} returns the logged clock reading, so {@code DtGuard} rebuilds the same
 * {@code LoopContext}.
 * <p>
 * To drive it, call {@link #advance()} and then one {@code Robot.update()} per loop.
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
    private final Clock clock = () -> loggedCtx.nowNs;

    private final HubIO hub;
    private final DriveIO drive;
    private final OdometryIO odometry;
    private final ImuIO imu;
    private final TurretIO turret;
    private final ShooterIO shooter;
    private final LiftIO lift;
    private final IndexerIO indexer;
    private final IntakeIO intake;
    private final ShovelIO shovel;
    private final WallSensorIO walls;
    private final LimelightIO limelight;
    private final WebcamIO webcam;
    private final RearWebcamIO rearWebcam;
    private final LedIO led;
    private final GamepadIO gamepads;
    private final MatchIO match;

    public ReplayParts(ReplayLog log) {
        this.log = log;
        this.schema = log.schema();
        recorded = new LogRecord[schema.outputGroups()];
        recordedThisLoop = new boolean[schema.outputGroups()];
        for (int g = 0; g < recorded.length; g++) {
            recorded[g] = new LogRecord();
        }
        hub = new Hub();
        drive = new Drive();
        odometry = new Odometry();
        imu = new Imu();
        turret = new Turret();
        shooter = new Shooter();
        lift = new Lift();
        indexer = new Indexer();
        intake = new Intake();
        shovel = new Shovel();
        walls = new WallSensor();
        limelight = new Limelight();
        webcam = new Webcam();
        rearWebcam = new RearWebcam();
        led = new Led();
        gamepads = new Gamepad();
        match = new Match();
    }

    /** Moves to the next loop; false when the valid part of the log is used up. */
    public boolean advance() {
        if (cursor + 1 >= log.validLoops()) {
            cursor = log.validLoops();
            return false;
        }
        cursor++;
        Arrays.fill(recordedThisLoop, false);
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

    public Clock clock() {
        return clock;
    }

    /** What the replayed code gave output group {@code g} this loop (null when its IO was not called this loop). */
    public LogRecord replayedOutput(int g) {
        if (!recordedThisLoop[g]) {
            return null;
        }
        recorded[g].rewind();
        return recorded[g];
    }

    /** Fills {@code in} from the current loop's record of a group; left as it was when the log never wrote the group. */
    private void fill(int group, LogFields in) {
        byte[] b = cursor < 0 || cursor >= log.loops() ? null : log.input(cursor, group);
        if (b != null) {
            scratch.load(b, 0, b.length);
            in.read(scratch);
        }
    }

    @Override
    public boolean replaysExtras() {
        return true;
    }

    @Override
    public void readExtras(TimingInputs timing, TuningInputs tuning, WorkerInputs worker) {
        fill(schema.inputGroupIndex("Timing"), timing);
        fill(schema.inputGroupIndex("Tuning"), tuning);
        fill(schema.inputGroupIndex("Worker"), worker);
    }

    /** The IO of one log group. */
    private abstract class LogBacked<I extends LogFields, O extends LogFields> {
        private final int inputGroup;
        private final int outputGroup;

        LogBacked(String group) {
            inputGroup = schema.inputGroupIndex(group);
            outputGroup = schema.outputGroupIndex(group);
        }

        public void updateInputs(I in) {
            fill(inputGroup, in);
        }

        public void applyOutputs(O out) {
            LogRecord r = recorded[outputGroup];
            r.clear();
            out.write(r);
            r.flip();
            recordedThisLoop[outputGroup] = true;
        }
    }

    private final class Hub extends LogBacked<HubInputs, LogFields> implements HubIO {
        Hub() {
            super("Hub");
        }

        @Override
        public void beginLoop(long loopIndex, double tS) {
        }
    }

    private final class Drive extends LogBacked<DriveInputs, DriveOutputs> implements DriveIO {
        Drive() {
            super("Drive");
        }
    }

    private final class Odometry extends LogBacked<OdometryInputs, OdometryOutputs> implements OdometryIO {
        Odometry() {
            super("Odometry");
        }
    }

    private final class Imu extends LogBacked<ImuInputs, ImuOutputs> implements ImuIO {
        Imu() {
            super("Imu");
        }
    }

    private final class Turret extends LogBacked<TurretInputs, TurretOutputs> implements TurretIO {
        Turret() {
            super("Turret");
        }
    }

    private final class Shooter extends LogBacked<ShooterInputs, ShooterOutputs> implements ShooterIO {
        Shooter() {
            super("Shooter");
        }
    }

    private final class Lift extends LogBacked<LiftInputs, LiftOutputs> implements LiftIO {
        Lift() {
            super("Lift");
        }
    }

    private final class Indexer extends LogBacked<IndexerInputs, IndexerOutputs> implements IndexerIO {
        Indexer() {
            super("Indexer");
        }
    }

    private final class Intake extends LogBacked<IntakeInputs, IntakeOutputs> implements IntakeIO {
        Intake() {
            super("Intake");
        }
    }

    private final class Shovel extends LogBacked<ShovelInputs, ShovelOutputs> implements ShovelIO {
        Shovel() {
            super("Shovel");
        }
    }

    private final class WallSensor extends LogBacked<WallSensorInputs, WallSensorOutputs> implements WallSensorIO {
        WallSensor() {
            super("WallSensor");
        }
    }

    private final class Limelight extends LogBacked<LimelightInputs, LimelightOutputs> implements LimelightIO {
        Limelight() {
            super("Limelight");
        }
    }

    private final class Webcam extends LogBacked<WebcamInputs, WebcamOutputs> implements WebcamIO {
        Webcam() {
            super("Webcam");
        }
    }

    private final class RearWebcam extends LogBacked<RearWebcamInputs, RearWebcamOutputs> implements RearWebcamIO {
        RearWebcam() {
            super("RearWebcam");
        }
    }

    private final class Led extends LogBacked<LedInputs, LedOutputs> implements LedIO {
        Led() {
            super("Led");
        }
    }

    private final class Gamepad extends LogBacked<GamepadInputs, GamepadOutputs> implements GamepadIO {
        Gamepad() {
            super("Gamepad");
        }
    }

    private final class Match extends LogBacked<MatchInputs, LogFields> implements MatchIO {
        Match() {
            super("Match");
        }
    }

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
    public RearWebcamIO rearWebcam() {
        return rearWebcam;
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
}
