package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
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
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WebcamIO;

/**
 * The sim world's {@link Parts} (ARCHITECTURE.md 6.3, M1-PLAN.md 5.3): the 16 sim IOs over one {@link SimWorld} and
 * one {@link SimTiming} plan, sharing the robot's policies through {@link SimBus}. Robot code sees only the
 * {@code io} interfaces; the truth stays in the world. With the M5 ball world on ({@code SimWorld.Options.balls}) the
 * indexer, intake, and shooter IOs read it, and the health report lists its estimates.
 */
public final class SimParts implements Parts {
    final SimBus bus;
    final HubIOSim hub;
    final DriveIOSim drive;
    final OdometryIOSim odometry;
    final ImuIOSim imu;
    final TurretIOSim turret;
    final ShooterIOSim shooter;
    final LiftIOSim lift;
    final IndexerIOSim indexer;
    final IntakeIOSim intake;
    final ShovelIOSim shovel;
    final WallSensorIOSim walls;
    final LimelightIOSim limelight;
    final WebcamIOSim webcam;
    final LedIOSim led;
    /** The scripted gamepads (a scenario sets the sticks). */
    public final GamepadIOSim gamepads;
    final MatchIOSim match;
    private final HealthReport health = new HealthReport();

    public SimParts(SimWorld world, SimTiming timing) {
        bus = new SimBus(world, timing);
        hub = new HubIOSim(bus);
        drive = new DriveIOSim(bus);
        odometry = new OdometryIOSim(bus);
        imu = new ImuIOSim(bus);
        turret = new TurretIOSim(bus);
        shooter = new ShooterIOSim(bus);
        lift = new LiftIOSim(bus);
        indexer = new IndexerIOSim(bus);
        intake = new IntakeIOSim(bus);
        shovel = new ShovelIOSim(bus);
        walls = new WallSensorIOSim(bus);
        limelight = new LimelightIOSim(bus);
        webcam = new WebcamIOSim(world);
        led = new LedIOSim(bus);
        gamepads = new GamepadIOSim();
        gamepads.world = world;
        match = new MatchIOSim();
        bus.slowEffects = this::executeSlow;
        health.placeholder("sim shovel range, rate, and channel count [WAIT SHOVEL-SPEC-v2]");
        if (world.balls != null) {
            // M5 ball world: every capture, S1, gate, and drain value is an estimate until the M9 bench tests.
            health.placeholder("sim ball world: capture, S1 window, gate crank, FLOWER drain [est, M9 bench]");
        }
    }

    private void executeSlow(SlowWriteQueue.Kind kind, int device, int arg, double value) {
        drive.execute(kind, device, arg);
        odometry.execute(kind);
        imu.execute(kind);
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
        return bus.slow;
    }

    @Override
    public TxCounter tx() {
        return bus.tx;
    }

    @Override
    public Faults faults() {
        return bus.faults;
    }

    @Override
    public HealthReport health() {
        return health;
    }
}
