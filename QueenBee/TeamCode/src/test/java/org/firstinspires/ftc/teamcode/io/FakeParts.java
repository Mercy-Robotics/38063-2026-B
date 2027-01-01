package org.firstinspires.ftc.teamcode.io;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Scripted IOs for unit tests. Every call is recorded in {@link #events} ({@code "read:<io>"}, {@code "write:<io>"},
 * {@code "bulkClear"}, {@code "slow:<kind>"}), prefixed with the loop step when {@link #sectionSource} is set. Reads copy
 * {@link #script}, writes copy into {@link #written}, both through a log record so every field is copied.
 */
public final class FakeParts implements Parts {
    /** The inputs every read copies from; tests set its fields. */
    public final Inputs script = new Inputs();
    /** The last outputs each write received. */
    public final Outputs written = new Outputs();
    /** Every call, in order. */
    public final List<String> events = new ArrayList<>();
    /** Tags each event with the current loop step (for example {@code robot::currentSection}). */
    public Supplier<Object> sectionSource;
    /** An event name ({@code "read:turret"}) whose call throws. */
    public String throwOn;

    public final TxCounter tx = new TxCounter();
    public final Faults faults = new Faults();
    public final HealthReport health = new HealthReport();
    public final List<String> slowExecuted = new ArrayList<>();
    public final SlowWriteQueue slow = new SlowWriteQueue(tx, (kind, device, arg, value) -> {
        slowExecuted.add(kind.name());
        record("slow:" + kind.name());
    });

    private final LogRecord copy = new LogRecord();
    private final HubIO hub = new Hub();
    private final DriveIO drive = new Drive();
    private final OdometryIO odometry = new Odometry();
    private final ImuIO imu = new Imu();
    private final TurretIO turret = new Turret();
    private final ShooterIO shooter = new Shooter();
    private final LiftIO lift = new Lift();
    private final IndexerIO indexer = new Indexer();
    private final IntakeIO intake = new Intake();
    private final ShovelIO shovel = new Shovel();
    private final WallSensorIO walls = new WallSensor();
    private final LimelightIO limelight = new Limelight();
    private final WebcamIO webcam = new Webcam();
    private final RearWebcamIO rearWebcam = new RearWebcam();
    private final LedIO led = new Led();
    private final GamepadIO gamepads = new Gamepad();
    private final MatchIO match = new Match();

    public FakeParts() {
        script.match.phase = MatchInputs.Phase.RUNNING;
        script.match.started = true;
        script.gamepad.connected[0] = true;
        script.odometry.connected = true;
        script.odometry.status = OdometryInputs.Status.READY;
    }

    /** Events whose text contains {@code part}. */
    public List<String> eventsWith(String part) {
        List<String> out = new ArrayList<>();
        for (String e : events) {
            if (e.contains(part)) {
                out.add(e);
            }
        }
        return out;
    }

    /** Writes of one IO since construction ({@code "turret"}). */
    public int writes(String io) {
        return eventsWith("write:" + io).size();
    }

    /** Records one event (tests also record their hooks here, so one list holds the whole loop). */
    public void record(String name) {
        Object s = sectionSource == null ? null : sectionSource.get();
        events.add(s == null ? name : s + " " + name);
        if (name.equals(throwOn)) {
            throw new IllegalStateException("scripted failure: " + name);
        }
    }

    private void copy(LogFields from, LogFields to) {
        copy.clear();
        from.write(copy);
        copy.flip();
        to.read(copy);
    }

    private abstract class Scripted<I extends LogFields, O extends LogFields> {
        private final String name;
        private final I scripted;
        private final O written;

        Scripted(String name, I scripted, O written) {
            this.name = name;
            this.scripted = scripted;
            this.written = written;
        }

        public void updateInputs(I in) {
            record("read:" + name);
            copy(scripted, in);
        }

        public void applyOutputs(O out) {
            record("write:" + name);
            copy(out, written);
        }
    }

    private final class Hub extends Scripted<HubInputs, LogFields> implements HubIO {
        Hub() {
            super("hub", script.hub, null);
        }

        @Override
        public void beginLoop(long loopIndex, double tS) {
            record("bulkClear");
        }
    }

    private final class Drive extends Scripted<DriveInputs, DriveOutputs> implements DriveIO {
        Drive() {
            super("drive", script.drive, written.drive);
        }
    }

    private final class Odometry extends Scripted<OdometryInputs, OdometryOutputs> implements OdometryIO {
        Odometry() {
            super("odometry", script.odometry, written.odometry);
        }
    }

    private final class Imu extends Scripted<ImuInputs, ImuOutputs> implements ImuIO {
        Imu() {
            super("imu", script.imu, written.imu);
        }
    }

    private final class Turret extends Scripted<TurretInputs, TurretOutputs> implements TurretIO {
        Turret() {
            super("turret", script.turret, written.turret);
        }
    }

    private final class Shooter extends Scripted<ShooterInputs, ShooterOutputs> implements ShooterIO {
        Shooter() {
            super("shooter", script.shooter, written.shooter);
        }
    }

    private final class Lift extends Scripted<LiftInputs, LiftOutputs> implements LiftIO {
        Lift() {
            super("lift", script.lift, written.lift);
        }
    }

    private final class Indexer extends Scripted<IndexerInputs, IndexerOutputs> implements IndexerIO {
        Indexer() {
            super("indexer", script.indexer, written.indexer);
        }
    }

    private final class Intake extends Scripted<IntakeInputs, IntakeOutputs> implements IntakeIO {
        Intake() {
            super("intake", script.intake, written.intake);
        }
    }

    private final class Shovel extends Scripted<ShovelInputs, ShovelOutputs> implements ShovelIO {
        Shovel() {
            super("shovel", script.shovel, written.shovel);
        }
    }

    private final class WallSensor extends Scripted<WallSensorInputs, WallSensorOutputs> implements WallSensorIO {
        WallSensor() {
            super("walls", script.walls, written.walls);
        }
    }

    private final class Limelight extends Scripted<LimelightInputs, LimelightOutputs> implements LimelightIO {
        Limelight() {
            super("limelight", script.limelight, written.limelight);
        }
    }

    private final class Webcam extends Scripted<WebcamInputs, WebcamOutputs> implements WebcamIO {
        Webcam() {
            super("webcam", script.webcam, written.webcam);
        }
    }

    private final class RearWebcam extends Scripted<RearWebcamInputs, RearWebcamOutputs> implements RearWebcamIO {
        RearWebcam() {
            super("rearWebcam", script.rearWebcam, written.rearWebcam);
        }
    }

    private final class Led extends Scripted<LedInputs, LedOutputs> implements LedIO {
        Led() {
            super("led", script.led, written.led);
        }
    }

    private final class Gamepad extends Scripted<GamepadInputs, GamepadOutputs> implements GamepadIO {
        Gamepad() {
            super("gamepad", script.gamepad, written.gamepad);
        }
    }

    private final class Match extends Scripted<MatchInputs, LogFields> implements MatchIO {
        Match() {
            super("match", script.match, null);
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
        return slow;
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
