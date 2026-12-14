package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

import java.util.SplittableRandom;

/**
 * The desktop world (ARCHITECTURE.md 19, M1-PLAN.md 5.3): plain Java, a fixed 2 ms physics step (the last sub-step
 * shortened to land exactly on a read, write, or capture time), seeded {@code SplittableRandom} only, no wall clock,
 * and the truth ({@link #chassis}) kept apart from the sensors. Time is held in integer nanoseconds so every step
 * boundary is exact.
 *
 * <p>Plants (simple forms, G19): drive (full or simple check), Pinpoint at tick level, hub IMU, turret, flywheel, hood,
 * lift, indexer roller, gate crank, intake roller and visor, the FLOWER shovel, wall rays against the perimeter,
 * battery, Expansion Hub link. The Limelight (connected, no tags), webcam (empty), and LED (records) need no plant.
 */
public final class SimWorld {
    /** The physics step, ns (2 ms). */
    public static final long STEP_NS = 2_000_000L;

    /** Run options. */
    public static final class Options {
        public long seed = 1L;
        public DrivePlant.Model drive = DrivePlant.Model.FULL;
        /** Draw the per-seed spreads and sensor noise of TEST-PLAN.md 6.3 (off = nominal, noise-free plants). */
        public boolean spread = true;
        /** Start the Pinpoint with its settings already matching {@code QbConfig} (M1: no code writes them yet). */
        public boolean pinpointPreconfigured = true;
        /** Shovel feedback channels, 1 or 2 [WAIT SHOVEL-SPEC-v2]. */
        public int shovelChannels = 1;
        /** Start pose, frame F (m, rad). */
        public double startXM = 0.6;
        public double startYM = 0.6;
        public double startHeadingRad = 0.0;

        public Options seed(long s) {
            seed = s;
            return this;
        }

        public Options drive(DrivePlant.Model m) {
            drive = m;
            return this;
        }

        public Options spread(boolean on) {
            spread = on;
            return this;
        }

        public Options start(double xM, double yM, double headingRad) {
            startXM = xM;
            startYM = yM;
            startHeadingRad = headingRad;
            return this;
        }
    }

    public final Options options;
    /** The truth. Robot code never reads it. */
    public final SimChassis chassis = new SimChassis();

    final DrivePlant drive;
    final PinpointPlant pinpoint;
    final ImuPlant imu;
    final TurretPlant turret;
    final FlywheelPlant flywheel;
    final ServoPlant hood;
    final LiftPlant lift;
    final RollerPlant indexer;
    final RollerPlant gate;
    final RollerPlant intake;
    final ServoPlant visor;
    final ShovelPlant shovel;
    final WallRays walls;
    final BatteryPlant battery;
    final HubLinkPlant hubLink = new HubLinkPlant();
    /** The LED's last position (records only). */
    double ledPos;
    long ledWrites;

    private final SimCommand[] commands;
    private long tNs;
    private long steps;

    public SimWorld(Options options) {
        this.options = options;
        SplittableRandom root = new SplittableRandom(options.seed);
        boolean spread = options.spread;
        drive = new DrivePlant(options.drive, new SimNoise(root.split()), spread);
        pinpoint = new PinpointPlant(new SimNoise(root.split()), spread, options.pinpointPreconfigured);
        imu = new ImuPlant(new SimNoise(root.split()), spread);
        turret = new TurretPlant(new SimNoise(root.split()), spread);
        flywheel = new FlywheelPlant(new SimNoise(root.split()), spread);
        hood = new ServoPlant(new SimNoise(root.split()), QbConfig.Hood.STOP_LOW_RAD, QbConfig.Hood.STOP_HIGH_RAD,
                StrictMath.toRadians(140.0), 0.04, 0.0, spread ? 0.005 : 0.0);
        lift = new LiftPlant(new SimNoise(root.split()), spread);
        indexer = new RollerPlant(QbConfig.Indexer.MOTOR_FREE_RAD_PER_S / 3.7, 103.8, 0.05, 9.2);
        gate = new RollerPlant(StrictMath.toRadians(300.0), 0.0, 0.03, 0.0);
        intake = new RollerPlant(QbConfig.Intake.MOTOR_FREE_RAD_PER_S / 5.2, 145.1, 0.05, 9.2);
        visor = new ServoPlant(new SimNoise(root.split()), 0.0, StrictMath.toRadians(120.0),
                StrictMath.toRadians(300.0), 0.04, 0.0, spread ? 0.005 : 0.0);
        shovel = new ShovelPlant(new SimNoise(root.split()), options.shovelChannels);
        walls = new WallRays(new SimNoise(root.split()), spread);
        battery = new BatteryPlant(new SimNoise(root.split()), spread);
        commands = new SimCommand[]{drive.power[0], drive.power[1], drive.power[2], drive.power[3], drive.brake,
                turret.power, flywheel.power, hood.position, lift.power, indexer.power, gate.power, intake.power,
                visor.position, shovel.pivot.position};
        chassis.place(options.startXM, options.startYM, options.startHeadingRad);
        imu.powerUp(options.startHeadingRad);
        walls.step(chassis, 0.0);
    }

    /** The sim clock, ns since the run began. */
    public long nowNs() {
        return tNs;
    }

    /** The sim clock, seconds. */
    public double nowS() {
        return tNs * 1e-9;
    }

    /** Physics steps taken (sub-steps count once each). */
    public long steps() {
        return steps;
    }

    /**
     * Advances the physics to {@code targetNs}: 2 ms steps, each cut short to land exactly on the next pending write
     * or on the target. Never moves backward.
     */
    public void advanceToNs(long targetNs) {
        while (tNs < targetNs) {
            landCommands();
            long next = Math.min(tNs + STEP_NS, targetNs);
            for (SimCommand cmd : commands) {
                long at = cmd.pendingAtNs();
                if (at > tNs && at < next) {
                    next = at;
                }
            }
            step((next - tNs) * 1e-9);
            tNs = next;
            steps++;
        }
        landCommands();
    }

    private void landCommands() {
        for (SimCommand cmd : commands) {
            cmd.land(tNs);
        }
    }

    private void step(double h) {
        double v = battery.volts;
        double x0 = chassis.xM;
        double y0 = chassis.yM;
        double psi0 = chassis.headingRad;
        drive.step(chassis, v, h);
        double dx = chassis.xM - x0;
        double dy = chassis.yM - y0;
        double dPsi = chassis.headingRad - psi0;
        double mid = psi0 + dPsi / 2.0;
        double c = StrictMath.cos(mid);
        double s = StrictMath.sin(mid);
        pinpoint.step(c * dx + s * dy, -s * dx + c * dy, dPsi, chassis.omegaRadPerS, h);
        imu.step(chassis, h);
        turret.step(h);
        flywheel.step(v, h);
        hood.step(h);
        lift.step(v, h);
        indexer.step(v, h);
        gate.step(v, h);
        intake.step(v, h);
        visor.step(h);
        shovel.step(h);
        walls.step(chassis, h);
        battery.step(nowS() + h, drive.currentA + flywheel.currentA + lift.currentA + indexer.currentA
                + intake.currentA);
    }

    /**
     * A hash of the whole physical state (truth, plants, battery, clock): equal hashes mean the same world, bit for bit
     * ({@code SimStateHashTest}).
     */
    public long stateHash() {
        long h = 1125899906842597L;
        h = mix(h, tNs);
        h = mix(h, chassis.xM);
        h = mix(h, chassis.yM);
        h = mix(h, chassis.headingRad);
        h = mix(h, chassis.vxMps);
        h = mix(h, chassis.vyMps);
        h = mix(h, chassis.omegaRadPerS);
        h = mix(h, pinpoint.xMm);
        h = mix(h, pinpoint.yMm);
        h = mix(h, pinpoint.headingRad);
        h = mix(h, pinpoint.xTicks);
        h = mix(h, pinpoint.yTicks);
        h = mix(h, imu.yawRad);
        h = mix(h, turret.angleRad);
        h = mix(h, flywheel.motorRadPerS);
        h = mix(h, hood.angleRad);
        h = mix(h, lift.posM);
        h = mix(h, indexer.angleRad);
        h = mix(h, intake.angleRad);
        h = mix(h, shovel.pivot.angleRad);
        h = mix(h, battery.volts);
        for (int i = 0; i < 4; i++) {
            h = mix(h, walls.reportedM[i]);
        }
        return h;
    }

    private static long mix(long h, double v) {
        return mix(h, Double.doubleToRawLongBits(v));
    }

    private static long mix(long h, long v) {
        h ^= v;
        h *= 0x100000001b3L;
        return h ^ (h >>> 29);
    }
}
