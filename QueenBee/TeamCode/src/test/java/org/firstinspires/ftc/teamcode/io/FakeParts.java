package org.firstinspires.ftc.teamcode.io;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Scripted IOs for unit tests (ARCHITECTURE.md 6.3): every call is recorded in {@link #events} ({@code "read:<io>"},
 * {@code "write:<io>"}, {@code "bulkClear"}, {@code "slow:<kind>"}), tagged with the loop step when a
 * {@link #sectionSource} is set ({@code "READ read:hub"}). Each IO's {@code updateInputs} copies the matching object of
 * {@link #script} (through the log record, so every field is copied); each {@code applyOutputs} copies what it was given
 * into {@link #written} and counts it. {@link #throwOn} makes one call throw. Real {@link SlowWriteQueue},
 * {@link TxCounter}, {@link Faults}, and {@link HealthReport}; no transactions are counted by the fakes themselves.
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
    public final SlowWriteQueue slow = new SlowWriteQueue(tx, new SlowWriteQueue.Executor() {
        @Override
        public void execute(SlowWriteQueue.Kind kind, int device, int arg, double value) {
            slowExecuted.add(kind.name());
            record("slow:" + kind.name());
        }
    });

    private final LogRecord copy = new LogRecord();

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

    private LogRecord start() {
        copy.clear();
        return copy;
    }

    private LogRecord flip() {
        copy.flip();
        return copy;
    }

    // ------------------------------------------------------------------------------------------------ the IOs

    private final HubIO hub = new HubIO() {
        @Override
        public void updateInputs(HubInputs in) {
            record("read:hub");
            script.hub.write(start());
            in.read(flip());
        }

        @Override
        public void beginLoop(long loopIndex, double tS) {
            record("bulkClear");
        }
    };

    private final DriveIO drive = new DriveIO() {
        @Override
        public void updateInputs(DriveInputs in) {
            record("read:drive");
            script.drive.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(DriveOutputs out) {
            record("write:drive");
            out.write(start());
            written.drive.read(flip());
        }
    };

    private final OdometryIO odometry = new OdometryIO() {
        @Override
        public void updateInputs(OdometryInputs in) {
            record("read:odometry");
            script.odometry.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(OdometryOutputs out) {
            record("write:odometry");
            out.write(start());
            written.odometry.read(flip());
        }
    };

    private final ImuIO imu = new ImuIO() {
        @Override
        public void updateInputs(ImuInputs in) {
            record("read:imu");
            script.imu.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(ImuOutputs out) {
            record("write:imu");
            out.write(start());
            written.imu.read(flip());
        }
    };

    private final TurretIO turret = new TurretIO() {
        @Override
        public void updateInputs(TurretInputs in) {
            record("read:turret");
            script.turret.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(TurretOutputs out) {
            record("write:turret");
            out.write(start());
            written.turret.read(flip());
        }
    };

    private final ShooterIO shooter = new ShooterIO() {
        @Override
        public void updateInputs(ShooterInputs in) {
            record("read:shooter");
            script.shooter.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(ShooterOutputs out) {
            record("write:shooter");
            out.write(start());
            written.shooter.read(flip());
        }
    };

    private final LiftIO lift = new LiftIO() {
        @Override
        public void updateInputs(LiftInputs in) {
            record("read:lift");
            script.lift.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(LiftOutputs out) {
            record("write:lift");
            out.write(start());
            written.lift.read(flip());
        }
    };

    private final IndexerIO indexer = new IndexerIO() {
        @Override
        public void updateInputs(IndexerInputs in) {
            record("read:indexer");
            script.indexer.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(IndexerOutputs out) {
            record("write:indexer");
            out.write(start());
            written.indexer.read(flip());
        }
    };

    private final IntakeIO intake = new IntakeIO() {
        @Override
        public void updateInputs(IntakeInputs in) {
            record("read:intake");
            script.intake.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(IntakeOutputs out) {
            record("write:intake");
            out.write(start());
            written.intake.read(flip());
        }
    };

    private final ShovelIO shovel = new ShovelIO() {
        @Override
        public void updateInputs(ShovelInputs in) {
            record("read:shovel");
            script.shovel.write(start());
            in.read(flip());
            in.maskUnusedChannels();
        }

        @Override
        public void applyOutputs(ShovelOutputs out) {
            record("write:shovel");
            out.write(start());
            written.shovel.read(flip());
        }
    };

    private final WallSensorIO walls = new WallSensorIO() {
        @Override
        public void updateInputs(WallSensorInputs in) {
            record("read:walls");
            script.walls.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(WallSensorOutputs out) {
            record("write:walls");
            out.write(start());
            written.walls.read(flip());
        }
    };

    private final LimelightIO limelight = new LimelightIO() {
        @Override
        public void updateInputs(LimelightInputs in) {
            record("read:limelight");
            script.limelight.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(LimelightOutputs out) {
            record("write:limelight");
            out.write(start());
            written.limelight.read(flip());
        }
    };

    private final WebcamIO webcam = new WebcamIO() {
        @Override
        public void updateInputs(WebcamInputs in) {
            record("read:webcam");
            script.webcam.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(WebcamOutputs out) {
            record("write:webcam");
            out.write(start());
            written.webcam.read(flip());
        }
    };

    private final LedIO led = new LedIO() {
        @Override
        public void updateInputs(LedInputs in) {
            record("read:led");
            script.led.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(LedOutputs out) {
            record("write:led");
            out.write(start());
            written.led.read(flip());
        }
    };

    private final GamepadIO gamepads = new GamepadIO() {
        @Override
        public void updateInputs(GamepadInputs in) {
            record("read:gamepad");
            script.gamepad.write(start());
            in.read(flip());
        }

        @Override
        public void applyOutputs(GamepadOutputs out) {
            record("write:gamepad");
            out.write(start());
            written.gamepad.read(flip());
        }
    };

    private final MatchIO match = new MatchIO() {
        @Override
        public void updateInputs(MatchInputs in) {
            record("read:match");
            script.match.write(start());
            in.read(flip());
        }
    };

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
