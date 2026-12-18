package org.firstinspires.ftc.teamcode.io.hardware;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WebcamIO;

import java.util.ArrayList;
import java.util.List;

/**
 * The robot's {@link Parts} (ARCHITECTURE.md 6.3, 7.1; M1-PLAN.md section 4): every real IO, built once from the
 * generated {@link Ports} names. <b>INIT never throws</b>: a missing device (a wrong name, a wrong type, or a lookup that
 * threw) builds the same IO with no device (a no-op that reads disconnected and sends nothing) and one
 * {@link HealthReport} finding, for example "pinpoint not found: check CH I2C 3 cable and config name". The drive motors,
 * the Pinpoint, and the Control Hub are FATAL (the robot cannot drive or localize without them); the shovel ports and
 * each unmeasured field key ({@code FieldConfig.UNMEASURED_COUNT}, [MEASURE]) are PLACEHOLDER ([WAIT SHOVEL-SPEC-v2],
 * docs/FIELD-MEASURE.md); everything else is a WARNING.
 * <p>
 * At build time it also queues the INIT slow writes (one per loop through {@link SlowWriteQueue}, ARCHITECTURE.md 5.6):
 * each motor's zero-power behavior and run mode, the over-current alert on each EH motor, and the IMU initialization.
 * No servo PWM enable is queued (an enable with no position can move a servo in INIT; the first position write enables
 * it). The Pinpoint gets nothing until {@code PinpointSetup} asks (no position write ever).
 */
@PortedFrom("skeleton:hardware/Devices.java")
public final class HardwareParts implements Parts {
    /** The over-current alert written on each EH motor at INIT (A): about 65% of a 5203's 12 V stall current [est,
     *  MEASURE at the bench; home: {@code QbTuning.Io}, owned by JamWatch in M5]. */
    static final double JAM_CURRENT_ALERT_A = QbTuning.Io.JAM_CURRENT_ALERT_A;
    /** Write-cache channels: 9 motors, 9 servo channels, room to spare. */
    static final int CACHE_CHANNELS = 32;

    private final TxCounter tx = new TxCounter();
    private final Faults faults = new Faults();
    private final HealthReport health = new HealthReport();
    private final OutputCache cache = new OutputCache(tx, CACHE_CHANNELS);
    private final SlowTarget[] targets = new SlowTarget[Faults.CAPACITY];
    private final SlowWriteQueue slow = new SlowWriteQueue(tx, this::slowWrite);
    private final HardwareLoop loop;
    private final DeviceSource src;

    private final HubIOHardware hub;
    private final DriveIOHardware drive;
    private final OdometryIOHardware odometry;
    private final ImuIOHardware imu;
    private final TurretIOHardware turret;
    private final ShooterIOHardware shooter;
    private final LiftIOHardware lift;
    private final IndexerIOHardware indexer;
    private final IntakeIOHardware intake;
    private final ShovelIOHardware shovel;
    private final WallSensorIOHardware walls;
    private final LimelightIOHardware limelight;
    private final WebcamIOHardware webcam;
    private final LedIOHardware led;
    private final GamepadIOHardware gamepads;
    private final MatchIOHardware match;

    private final List<CachedOutput> chOutputs = new ArrayList<>();
    private final List<CachedOutput> ehOutputs = new ArrayList<>();

    /** The robot's parts from the OpMode's hardware map and gamepads. {@code match} null = INIT forever. */
    public static HardwareParts create(HardwareMap map, Gamepad g1, Gamepad g2, MatchSource match) {
        return new HardwareParts(new HardwareMapSource(map, g1, g2), MonotonicClock.INSTANCE, match);
    }

    HardwareParts(DeviceSource src, Clock clock, MatchSource matchSource) {
        this.src = src;
        this.loop = new HardwareLoop(clock);
        HealthReport.Level fatal = HealthReport.Level.FATAL;
        HealthReport.Level warn = HealthReport.Level.WARNING;
        HealthReport.Level wait = HealthReport.Level.PLACEHOLDER;

        // Hubs.
        Dev.Hub chDev = src.hub(true);
        Dev.Hub ehDev = src.hub(false);
        if (chDev == null) {
            health.missingDevice(fatal, "Control Hub", "Control Hub USB");
        }
        if (ehDev == null) {
            health.missingDevice(warn, "Expansion Hub", "RS485");
        }
        hub = new HubIOHardware(chDev, ehDev, loop, tx, faults, cache);

        // Drive (CH motors 0 to 3); frontLeft also carries the turret Through Bore.
        CachedMotor fl = motor(Ports.FRONT_LEFT, QbConfig.Directions.FRONT_LEFT, true, fatal);
        CachedMotor bl = motor(Ports.BACK_LEFT, QbConfig.Directions.BACK_LEFT, true, fatal);
        CachedMotor fr = motor(Ports.FRONT_RIGHT, QbConfig.Directions.FRONT_RIGHT, true, fatal);
        CachedMotor br = motor(Ports.BACK_RIGHT, QbConfig.Directions.BACK_RIGHT, true, fatal);
        drive = new DriveIOHardware(fl, bl, fr, br);

        // Localization.
        Dev.Pinpoint pp = src.pinpoint(Ports.PINPOINT);
        if (pp == null) {
            missing(fatal, Ports.PINPOINT, Ports.Kind.I2C);
        }
        odometry = new OdometryIOHardware(pp, loop, tx, faults, slow);
        targets[odometry.id()] = odometry;

        Dev.Imu imuDev = src.imu(Ports.IMU);
        if (imuDev == null) {
            missing(warn, Ports.IMU, Ports.Kind.I2C);
        }
        imu = new ImuIOHardware(imuDev, loop, tx, faults, slow);
        targets[imu.id()] = imu;
        imu.queueSetup();

        // Turret (CH servos 0 and 1, the Through Bore on frontLeft's encoder port).
        CachedCrServo turretA = crServo(Ports.TURRET_A, QbConfig.Directions.TURRET_A, warn);
        CachedCrServo turretB = crServo(Ports.TURRET_B, QbConfig.Directions.TURRET_B, warn);
        turret = new TurretIOHardware(turretA, turretB, fl, reversed(QbConfig.Directions.TURRET_ENCODER), loop);

        // Shooter (EH motor 0, CH servo 2, CH analog 2).
        CachedMotor flywheel = motor(Ports.FLYWHEEL, QbConfig.Directions.FLYWHEEL, false, warn);
        CachedServo hood = servo(Ports.HOOD, QbConfig.Directions.HOOD, warn);
        Dev.Analog hoodFb = analog(Ports.HOOD_FEEDBACK, warn);
        shooter = new ShooterIOHardware(flywheel, hood, hoodFb, ehDev, loop);

        // Lift (EH motor 1).
        CachedMotor liftMotor = motor(Ports.LIFT, QbConfig.Directions.LIFT, true, warn);
        lift = new LiftIOHardware(liftMotor, reversed(QbConfig.Directions.LIFT_ENCODER), ehDev, loop);

        // Indexer (EH motor 3, CH servo 3, CH I2C 1, CH digital 3).
        CachedMotor indexerMotor = motor(Ports.INDEXER, QbConfig.Directions.INDEXER, true, warn);
        CachedCrServo gate = crServo(Ports.GATE, QbConfig.Directions.GATE, warn);
        Dev.Color s1 = src.color(Ports.S1_COLOR);
        if (s1 == null) {
            missing(warn, Ports.S1_COLOR, Ports.Kind.I2C);
        }
        Dev.Digital s2 = src.digital(Ports.S2_BEAM);
        if (s2 == null) {
            missing(warn, Ports.S2_BEAM, Ports.Kind.DIGITAL);
        }
        indexer = new IndexerIOHardware(indexerMotor, gate, s1, s2, ehDev, loop, tx, faults);

        // Intake (EH motor 2, CH servo 4, CH analog 1 and 0).
        CachedMotor intakeMotor = motor(Ports.INTAKE, QbConfig.Directions.INTAKE, false, warn);
        CachedServo visor = servo(Ports.VISOR, QbConfig.Directions.VISOR, warn);
        Dev.Analog visorFb = analog(Ports.VISOR_FEEDBACK, warn);
        Dev.Analog s3 = analog(Ports.S3_LASER, warn);
        intake = new IntakeIOHardware(intakeMotor, visor, visorFb, s3, ehDev, loop);

        // FLOWER shovel v2 (FLOWER only, never a floor scoop): channel 0 on the reserved v1 ports; channel 1's ports
        // are [WAIT SHOVEL-SPEC-v2], so it is built missing and never sent (ShovelIO.CHANNELS = 1).
        CachedServo shovel0 = servo(Ports.SHOVEL, QbConfig.Directions.SHOVEL, wait);
        Dev.Analog shovelFb0 = analog(Ports.SHOVEL_FEEDBACK, wait);
        CachedServo shovel1 = new CachedServo(null, "shovel channel 1 [WAIT SHOVEL-SPEC-v2]", OutputCache.HUB_EH,
                false, cache, faults, slow);
        shovel = new ShovelIOHardware(shovel0, shovel1, shovelFb0, null, ShovelIO.CHANNELS, loop);
        health.placeholder("FLOWER shovel v2 channels and ports [WAIT SHOVEL-SPEC-v2]");
        // Field values still at a manual-derived default until the team measures its own field (docs/FIELD-MEASURE.md).
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            health.placeholder("field " + FieldConfig.unmeasuredKey(i) + " [MEASURE]");
        }

        // Wall sensors (CH I2C 2; CH analog 3; EH analog 1 and 3).
        Dev.Range front = src.range(Ports.WALL_FRONT);
        if (front == null) {
            missing(warn, Ports.WALL_FRONT, Ports.Kind.I2C);
        }
        walls = new WallSensorIOHardware(front, analog(Ports.WALL_LEFT, warn), analog(Ports.WALL_RIGHT, warn),
                analog(Ports.WALL_REAR, warn), loop, tx, faults);

        // Vision (CH USB).
        Dev.Limelight ll = src.limelight(Ports.LIMELIGHT);
        if (ll == null) {
            missing(warn, Ports.LIMELIGHT, Ports.Kind.USB);
        }
        limelight = new LimelightIOHardware(ll, loop, faults);
        boolean cam = src.webcam(Ports.WEBCAM);
        if (!cam) {
            missing(warn, Ports.WEBCAM, Ports.Kind.USB);
        }
        WebcamName camName = cam ? src.webcamName(Ports.WEBCAM) : null;
        webcam = camName != null ? new WebcamIOHardware(camName) : new WebcamIOHardware(cam);

        // Driver feedback and Driver Station.
        led = new LedIOHardware(servo(Ports.LED, "FORWARD", warn), loop);
        gamepads = new GamepadIOHardware(src.pad(0), src.pad(1), faults);
        match = new MatchIOHardware(matchSource, loop);

        // Hub recovery needs every output of each hub, and the EH readings that make the frozen-value fingerprint.
        hub.attach(chOutputs.toArray(new CachedOutput[0]), ehOutputs.toArray(new CachedOutput[0]),
                new CachedMotor[] {flywheel, liftMotor, intakeMotor, indexerMotor},
                new Dev.Analog[] {shovelFb0, analogQuiet(Ports.WALL_RIGHT), analogQuiet(Ports.WALL_REAR)});

        // INIT slow writes: motor modes and alerts (IMU queued above); servos queue nothing.
        for (CachedOutput o : chOutputs) {
            o.queueSetup();
        }
        for (CachedOutput o : ehOutputs) {
            o.queueSetup();
        }
    }

    // ---- building helpers (INIT only) -------------------------------------------------------------------------

    private CachedMotor motor(String name, String direction, boolean brake, HealthReport.Level level) {
        int hubId = hubId(name, Ports.Kind.MOTOR);
        Dev.Motor d = src.motor(name);
        if (d == null) {
            missing(level, name, Ports.Kind.MOTOR);
        }
        double alert = hubId == OutputCache.HUB_EH ? JAM_CURRENT_ALERT_A : Double.NaN;
        CachedMotor m = new CachedMotor(d, name, hubId, reversed(direction), brake, alert, cache, faults, slow);
        register(m, hubId);
        return m;
    }

    private CachedServo servo(String name, String direction, HealthReport.Level level) {
        int hubId = hubId(name, Ports.Kind.SERVO);
        Dev.Servo d = src.servo(name);
        if (d == null) {
            missing(level, name, Ports.Kind.SERVO);
        }
        CachedServo s = new CachedServo(d, name, hubId, reversed(direction), cache, faults, slow);
        register(s, hubId);
        return s;
    }

    private CachedCrServo crServo(String name, String direction, HealthReport.Level level) {
        int hubId = hubId(name, Ports.Kind.SERVO);
        Dev.CrServo d = src.crServo(name);
        if (d == null) {
            missing(level, name, Ports.Kind.SERVO);
        }
        CachedCrServo s = new CachedCrServo(d, name, hubId, reversed(direction), cache, faults, slow);
        register(s, hubId);
        return s;
    }

    private Dev.Analog analog(String name, HealthReport.Level level) {
        Dev.Analog a = src.analog(name);
        if (a == null) {
            missing(level, name, Ports.Kind.ANALOG);
        }
        return a;
    }

    /** The same lookup again, for the hub fingerprint, with no second finding. */
    private Dev.Analog analogQuiet(String name) {
        return src.analog(name);
    }

    private void register(CachedOutput o, int hubId) {
        targets[o.id] = o;
        (hubId == OutputCache.HUB_EH ? ehOutputs : chOutputs).add(o);
    }

    private void missing(HealthReport.Level level, String name, Ports.Kind kind) {
        health.missingDevice(level, name, where(name, kind));
    }

    /** The port as people say it ("CH motor 0", "EH analog 1"), from the generated {@link Ports} rows. */
    static String where(String name, Ports.Kind kind) {
        int i = index(name, kind);
        if (i < 0) {
            return "config name " + name;
        }
        return Ports.hub(i) + " " + kindLabel(kind) + " " + Ports.port(i);
    }

    private static String kindLabel(Ports.Kind kind) {
        switch (kind) {
            case I2C:
                return "I2C";
            case USB:
                return "USB";
            default:
                return kind.name().toLowerCase(java.util.Locale.ROOT);
        }
    }

    /** {@link OutputCache#HUB_CH} or {@link OutputCache#HUB_EH} for a port row (CH when the row is unknown). */
    static int hubId(String name, Ports.Kind kind) {
        int i = index(name, kind);
        return i >= 0 && Ports.hub(i) == Ports.Hub.EH ? OutputCache.HUB_EH : OutputCache.HUB_CH;
    }

    /** The {@link Ports} row with this name and kind, or -1. */
    static int index(String name, Ports.Kind kind) {
        for (int i = 0; i < Ports.COUNT; i++) {
            if (Ports.kind(i) == kind && name.equals(Ports.name(i))) {
                return i;
            }
        }
        return -1;
    }

    static boolean reversed(String direction) {
        return "REVERSE".equals(direction);
    }

    /** The slow-write executor: hands each write to the device registered under its id. Never throws. */
    private void slowWrite(SlowWriteQueue.Kind kind, int device, int arg, double value) {
        if (device < 0 || device >= targets.length || targets[device] == null) {
            return;
        }
        targets[device].slowWrite(kind, arg, value);
    }

    // ---- Parts ------------------------------------------------------------------------------------------------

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
    public void close() {
        webcam.close();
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

    /** The write cache (tests). */
    OutputCache outputCache() {
        return cache;
    }

    /** The shared hardware loop state (tests). */
    HardwareLoop hardwareLoop() {
        return loop;
    }
}
