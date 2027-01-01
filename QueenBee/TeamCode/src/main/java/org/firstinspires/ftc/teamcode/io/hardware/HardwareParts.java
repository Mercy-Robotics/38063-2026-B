package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport.Level;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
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
import org.firstinspires.ftc.teamcode.io.RearWebcamIO;
import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WebcamIO;

/**
 * The robot's {@link Parts}: every real IO, built once from the generated {@link Ports} names. <b>INIT never throws</b>: a
 * missing device builds the same IO with no device (it reads disconnected and sends nothing) and one {@link HealthReport}
 * finding. The drive motors, the Pinpoint, and the Control Hub are FATAL: the robot cannot drive or localize without them.
 */
public final class HardwareParts implements Parts {
    private static final int CACHE_CHANNELS = 32;

    private final TxCounter tx = new TxCounter();
    private final Faults faults = new Faults();
    private final HealthReport health = new HealthReport();
    private final OutputCache cache = new OutputCache(tx, CACHE_CHANNELS);
    /** The slow-write targets by {@link Faults} id. */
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
    private final RearWebcamIOHardware rearWebcam;
    private final LedIOHardware led;
    private final GamepadIOHardware gamepads;
    private final MatchIOHardware match;

    private final List<CachedOutput> chOutputs = new ArrayList<>();
    private final List<CachedOutput> ehOutputs = new ArrayList<>();

    /** {@code match} null stays in INIT. */
    public static HardwareParts create(HardwareMap map, Gamepad g1, Gamepad g2, MatchSource match) {
        return new HardwareParts(new HardwareMapSource(map, g1, g2), MonotonicClock.INSTANCE, match);
    }

    HardwareParts(DeviceSource src, Clock clock, MatchSource matchSource) {
        this.src = src;
        this.loop = new HardwareLoop(clock);

        Dev.Hub chDev = src.hub(true);
        Dev.Hub ehDev = src.hub(false);
        if (chDev == null) {
            health.missingDevice(Level.FATAL, "Control Hub", "Control Hub USB");
        }
        if (ehDev == null) {
            health.missingDevice(Level.WARNING, "Expansion Hub", "RS485");
        }
        hub = new HubIOHardware(chDev, ehDev, loop, tx, faults, cache);

        CachedMotor fl = motor(Ports.FRONT_LEFT, QbConfig.Directions.FRONT_LEFT, true, Level.FATAL);
        CachedMotor bl = motor(Ports.BACK_LEFT, QbConfig.Directions.BACK_LEFT, true, Level.FATAL);
        CachedMotor fr = motor(Ports.FRONT_RIGHT, QbConfig.Directions.FRONT_RIGHT, true, Level.FATAL);
        CachedMotor br = motor(Ports.BACK_RIGHT, QbConfig.Directions.BACK_RIGHT, true, Level.FATAL);
        drive = new DriveIOHardware(fl, bl, fr, br);

        odometry = new OdometryIOHardware(
                found(src.pinpoint(Ports.PINPOINT), Level.FATAL, Ports.PINPOINT, Ports.Kind.I2C), loop, tx, faults, slow);
        targets[odometry.id()] = odometry;
        imu = new ImuIOHardware(found(src.imu(Ports.IMU), Level.WARNING, Ports.IMU, Ports.Kind.I2C), loop, tx, faults,
                slow);
        targets[imu.id()] = imu;
        imu.queueSetup();

        CachedCrServo turretA = crServo(Ports.TURRET_A, QbConfig.Directions.TURRET_A);
        CachedCrServo turretB = crServo(Ports.TURRET_B, QbConfig.Directions.TURRET_B);
        turret = new TurretIOHardware(turretA, turretB, fl, reversed(QbConfig.Directions.TURRET_ENCODER), loop);

        CachedMotor flywheel = motor(Ports.FLYWHEEL, QbConfig.Directions.FLYWHEEL, false, Level.WARNING);
        CachedServo hood = servo(Ports.HOOD, QbConfig.Directions.HOOD, Level.WARNING);
        shooter = new ShooterIOHardware(flywheel, hood, analog(Ports.HOOD_FEEDBACK, Level.WARNING), ehDev, loop);

        CachedMotor liftMotor = motor(Ports.LIFT, QbConfig.Directions.LIFT, true, Level.WARNING);
        lift = new LiftIOHardware(liftMotor, reversed(QbConfig.Directions.LIFT_ENCODER), ehDev, loop);

        CachedMotor indexerMotor = motor(Ports.INDEXER, QbConfig.Directions.INDEXER, true, Level.WARNING);
        CachedCrServo gate = crServo(Ports.GATE, QbConfig.Directions.GATE);
        CachedServo escapement = servo(Ports.ESCAPEMENT, QbConfig.Directions.ESCAPEMENT, Level.WARNING);
        Dev.Color s1 = found(src.color(Ports.S1_COLOR), Level.WARNING, Ports.S1_COLOR, Ports.Kind.I2C);
        Dev.Digital s2 = found(src.digital(Ports.S2_BEAM), Level.WARNING, Ports.S2_BEAM, Ports.Kind.DIGITAL);
        indexer = new IndexerIOHardware(indexerMotor, gate, escapement, s1, s2, ehDev, loop, tx, faults);

        CachedMotor intakeMotor = motor(Ports.INTAKE, QbConfig.Directions.INTAKE, false, Level.WARNING);
        intake = new IntakeIOHardware(intakeMotor, analog(Ports.S3_LASER, Level.WARNING), ehDev, loop);

        // The shovel has one servo; the second channel is built missing and never sent.
        CachedServo shovel0 = servo(Ports.SHOVEL, QbConfig.Directions.SHOVEL, Level.PLACEHOLDER);
        Dev.Analog shovelFeedback0 = analog(Ports.SHOVEL_FEEDBACK, Level.PLACEHOLDER);
        CachedServo shovel1 = new CachedServo(null, "shovel channel 1 (not fitted)", OutputCache.HUB_EH,
                false, cache, faults, slow);
        shovel = new ShovelIOHardware(shovel0, shovel1, shovelFeedback0, null, ShovelIO.CHANNELS, loop);
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            health.placeholder("field " + FieldConfig.unmeasuredKey(i) + " [MEASURE]");
        }

        Dev.Range front = found(src.range(Ports.WALL_FRONT), Level.WARNING, Ports.WALL_FRONT, Ports.Kind.I2C);
        Dev.Analog left = analog(Ports.WALL_LEFT, Level.WARNING);
        Dev.Analog right = analog(Ports.WALL_RIGHT, Level.WARNING);
        Dev.Analog rear = analog(Ports.WALL_REAR, Level.WARNING);
        walls = new WallSensorIOHardware(front, left, right, rear, loop, tx, faults);

        limelight = new LimelightIOHardware(
                found(src.limelight(Ports.LIMELIGHT), Level.WARNING, Ports.LIMELIGHT, Ports.Kind.USB), loop, faults);
        // built first, so a failure here cannot touch the front webcam
        boolean backCam = src.webcam(Ports.REAR_WEBCAM);
        boolean posed = QbConfig.RearWebcam.CENTER_Z_M > 0.0;
        if (!backCam || !posed) {
            missing(Level.WARNING, backCam ? Ports.REAR_WEBCAM + " mount pose" : Ports.REAR_WEBCAM, Ports.Kind.USB);
        }
        rearWebcam = new RearWebcamIOHardware(backCam && posed ? src.webcamName(Ports.REAR_WEBCAM) : null, loop, faults);
        boolean cam = src.webcam(Ports.WEBCAM);
        if (!cam) {
            missing(Level.WARNING, Ports.WEBCAM, Ports.Kind.USB);
        }
        webcam = new WebcamIOHardware(cam, src.webcamName(Ports.WEBCAM));
        rearWebcam.yieldTo(webcam);

        led = new LedIOHardware(servo(Ports.LED, "FORWARD", Level.WARNING), loop);
        gamepads = new GamepadIOHardware(src.pad(0), src.pad(1), faults);
        match = new MatchIOHardware(matchSource, loop);

        hub.attach(chOutputs.toArray(new CachedOutput[0]), ehOutputs.toArray(new CachedOutput[0]),
                new CachedMotor[] {flywheel, liftMotor, intakeMotor, indexerMotor},
                new Dev.Analog[] {shovelFeedback0, right, rear});
        for (CachedOutput o : chOutputs) {
            o.queueSetup();
        }
        for (CachedOutput o : ehOutputs) {
            o.queueSetup();
        }
    }

    private CachedMotor motor(String name, String direction, boolean brake, Level level) {
        int hubId = hubId(name, Ports.Kind.MOTOR);
        Dev.Motor d = found(src.motor(name), level, name, Ports.Kind.MOTOR);
        double alert = hubId == OutputCache.HUB_EH ? HubIO.JAM_CURRENT_ALERT_A : Double.NaN;
        return register(new CachedMotor(d, name, hubId, reversed(direction), brake, alert, cache, faults, slow));
    }

    private CachedServo servo(String name, String direction, Level level) {
        Dev.Servo d = found(src.servo(name), level, name, Ports.Kind.SERVO);
        return register(new CachedServo(d, name, hubId(name, Ports.Kind.SERVO), reversed(direction), cache, faults,
                slow));
    }

    private CachedCrServo crServo(String name, String direction) {
        Dev.CrServo d = found(src.crServo(name), Level.WARNING, name, Ports.Kind.SERVO);
        return register(new CachedCrServo(d, name, hubId(name, Ports.Kind.SERVO), reversed(direction), cache, faults,
                slow));
    }

    private Dev.Analog analog(String name, Level level) {
        return found(src.analog(name), level, name, Ports.Kind.ANALOG);
    }

    /** {@code device} as given, with a health finding when it is missing. */
    private <T> T found(T device, Level level, String name, Ports.Kind kind) {
        if (device == null) {
            missing(level, name, kind);
        }
        return device;
    }

    private <T extends CachedOutput> T register(T o) {
        targets[o.id] = o;
        (o.hub == OutputCache.HUB_EH ? ehOutputs : chOutputs).add(o);
        return o;
    }

    private void missing(Level level, String name, Ports.Kind kind) {
        health.missingDevice(level, name, where(name, kind));
    }

    /** The port as people say it ("CH motor 0", "EH analog 1"). */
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
                return kind.name().toLowerCase(Locale.ROOT);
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

    /** The slow-write executor: hands each write to the device registered under its id. */
    private void slowWrite(SlowWriteQueue.Kind kind, int device, int arg, double value) {
        if (device < 0 || device >= targets.length || targets[device] == null) {
            return;
        }
        targets[device].slowWrite(kind, arg, value);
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

    @Override
    public void close() {
        rearWebcam.close();
        webcam.close();
    }
}
