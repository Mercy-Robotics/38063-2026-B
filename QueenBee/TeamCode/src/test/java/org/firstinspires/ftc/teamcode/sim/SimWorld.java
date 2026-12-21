package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.RobotTruth;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;

import java.util.SplittableRandom;

/**
 * The desktop world (ARCHITECTURE.md 19, M1-PLAN.md 5.3): plain Java, a fixed 2 ms physics step (the last sub-step
 * shortened to land exactly on a read, write, or capture time), seeded {@code SplittableRandom} only, no wall clock,
 * and the truth ({@link #chassis}) kept apart from the sensors. Time is held in integer nanoseconds so every step
 * boundary is exact.
 *
 * <p>Plants (simple forms, G19): drive (full or simple check), Pinpoint at tick level, hub IMU, turret, flywheel, hood,
 * lift, indexer roller, gate crank, escapement servo, intake roller, the FLOWER shovel, wall rays against the perimeter,
 * battery, Expansion Hub link. The Limelight (connected, no tags), webcam (empty), and LED (records) need no plant.
 *
 * <p>M3 (M3-PLAN.md 6; LOCALIZATION.md 18.2): the {@link HivePlant} (tilt states and TIPs), {@link FieldBlockers}
 * (balls, robots, the HIVE, FLOWERs) in the wall cones and the camera's view, the {@link TagCamera} behind the
 * Limelight ({@link Options#tags}), a truth history (pose, turret, lift; {@link #truthAt}) for the camera's capture
 * time, and scripted disturbances that land exactly on their times ({@link #at}): a hand on the robot ({@link #hand}:
 * a shove, a turn by hand, a carry with the pods off the tiles) and a bump ({@link #bump}: pods lifted and the IMU
 * tilted). All off by default, and the new plants draw from streams split after the M1 ones, so every M1 and M2 run
 * reads the same bits.
 *
 * <p>M5 (M5-PLAN.md 8; TEST-PLAN.md 6.3 to 6.5): the ball world ({@link Options#balls}, off by default) steps after the
 * plants each physics step: it reads the robot's truth through {@link BallRobot} and pushes back the roller loads, the
 * wheel dip, S1, and S2. Its stream is split after every M1 to M4 one, and with it off nothing new is drawn or mixed,
 * so every M1 to M4 golden reads the same bits.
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
        /** The cost table CHARGED charges; null = {@link IoCostTable#load()} (the golden runs pin the middle case). */
        public IoCostTable costTable;
        /**
         * The {@code LoopTimer}'s nanosecond source; null = the sim's transaction cursor ({@code BudgetHarness} passes
         * the real clock).
         */
        public NanoSource loopTimerNanos;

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

        public Options costTable(IoCostTable table) {
            costTable = table;
            return this;
        }

        public Options loopTimerNanos(NanoSource nanos) {
            loopTimerNanos = nanos;
            return this;
        }

        // M3 (all off by default).
        /** Serve AprilTag frames from a {@link TagCamera} (off: the M1 Limelight with no tags). */
        public boolean tags;
        /**
         * Each HIVE's start state, true for AUD UP: the match start (Competition Manual TU13 10.3: the down CELL is the
         * one that points at a FLOWER; Event Field Setup Guide 11.1: the red HIVE's up CELL on the audience side, the
         * blue HIVE's on the rear, scoring, side), so red AUD UP and blue REAR UP.
         */
        public boolean redHiveAudUp = true;
        public boolean blueHiveAudUp = false;
        /** Put the HIVE legs and the FLOWERs in the wall cones and the camera's view. */
        public boolean fieldBlockers;
        /** The Pinpoint's firmware version (1, 2, or 3), which decides what a failed read looks like. */
        public int pinpointFirmware = OdometryIOSim.DEVICE_VERSION;
        /**
         * The Pinpoint ignores the CRC enable (a firmware 3 unit whose CRC write never lands), so a failed read stays the
         * no-CRC (0, 0, 0) NOT_READY case even after the robot's {@code PinpointSetup} asks for CRC.
         */
        public boolean pinpointCrcIgnored;
        /** Probability that one Pinpoint read fails (zero bytes from the bus). */
        public double pinpointReadFailP;
        /**
         * About every Nth Pinpoint read fails (0 = off; the gap is N +/- N/2 reads, mean N), from read
         * {@link #pinpointReadFailPhase}: the TEST-PLAN 6.7 "every 2nd or 3rd read" pattern (R8's fault rates 1 in 10,
         * 1 in 3, 1 in 2).
         */
        public int pinpointReadFailEvery;
        public int pinpointReadFailPhase;
        /** An extra pod scale error on both pods (0.01 = 1%). */
        public double pinpointScaleError;
        /** The hub IMU's heading scale error. */
        public double imuScaleError;
        /**
         * {@code QbTuning.Loc.EST_MODE} for this run (0 SHADOW, 1 APPLY; M3 G19), set by {@link MatchRunner} before the
         * robot is built and before each of its loops, so two runners can run side by side ({@link ModeCompare}); -1
         * (the default, every M1 and M2 run) sets the shipping default ({@code MatchRunner.EST_DEFAULT}, SHADOW) when the
         * runner is built and leaves the tunable alone in its loops, so an APPLY run never leaks into a later test.
         */
        public int estMode = -1;

        // M5 (off by default).
        /** Run the ball world ({@link BallWorld}): balls, S1 and S2 truth, ball loads, the referee. */
        public boolean balls;
        /** Our alliance for the ball world's referee and human players. */
        public Alliance alliance = Alliance.RED;
        /** The shot truth world the ball world launches with. */
        public ShotTruthWorld.Kind ballTruth = ShotTruthWorld.Kind.NOMINAL;

        public Options balls(boolean on) {
            balls = on;
            return this;
        }

        public Options alliance(Alliance a) {
            alliance = a;
            return this;
        }

        public Options ballTruth(ShotTruthWorld.Kind kind) {
            ballTruth = kind;
            return this;
        }

        public Options tags(boolean on) {
            tags = on;
            return this;
        }

        public Options hives(boolean redAudUp, boolean blueAudUp) {
            redHiveAudUp = redAudUp;
            blueHiveAudUp = blueAudUp;
            return this;
        }

        public Options fieldBlockers(boolean on) {
            fieldBlockers = on;
            return this;
        }

        public Options pinpointFirmware(int version) {
            pinpointFirmware = version;
            return this;
        }

        public Options pinpointCrcIgnored(boolean ignored) {
            pinpointCrcIgnored = ignored;
            return this;
        }

        public Options pinpointReadFailP(double p) {
            pinpointReadFailP = p;
            return this;
        }

        public Options pinpointReadFailEvery(int every, int phase) {
            pinpointReadFailEvery = every;
            pinpointReadFailPhase = phase;
            return this;
        }

        public Options pinpointScaleError(double e) {
            pinpointScaleError = e;
            return this;
        }

        public Options imuScaleError(double e) {
            imuScaleError = e;
            return this;
        }

        public Options estMode(int mode) {
            estMode = mode;
            return this;
        }
    }

    /** Fields of one truth-history sample ({@link #truthAt}): x, y, heading, turn rate, turret, turret rate, lift. */
    static final int HISTORY_FIELDS = 7;
    /** History length in physics steps (2 s at 2 ms). */
    static final int HISTORY = 1024;
    /** Scripted events at most. */
    static final int MAX_EVENTS = 64;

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
    /** The escapement pads' Axon (no feedback wire; the plant keeps the old visor plant's noise stream). */
    final ServoPlant escapement;
    final ShovelPlant shovel;
    final WallRays walls;
    final BatteryPlant battery;
    final HubLinkPlant hubLink = new HubLinkPlant();
    /** The HIVEs (tilt states, TIPs, tag poses). */
    final HivePlant hives;
    /** Things that block the wall cones and the camera (null: none, the M1 form). */
    FieldBlockers blockers;
    /** The tag camera behind the Limelight (null: tags off). */
    final TagCamera tagCamera;
    /** The stream for failed Pinpoint reads ({@code OdometryIOSim}). */
    final SimNoise pinpointReads;
    /** The ball world (null: balls off, the M1 to M4 form). */
    final BallWorld balls;
    /**
     * AUTONOMY.md 11: the contact and agent layer (lane D), stepped after the ball world; {@code SimArena.NONE} (the
     * default) changes nothing. Its seed comes from a stream split after every older one ({@link #arenaSeed}).
     */
    public org.firstinspires.ftc.teamcode.sim.world.SimArena arena =
            org.firstinspires.ftc.teamcode.sim.world.SimArena.NONE;
    /** AUTONOMY.md 11: the webcam model (lane B); {@code SimWebcamModel.NONE} (the default) reports no frames. */
    public org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel webcamModel =
            org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel.NONE;
    /** The seed for the arena and the webcam model (split after the M5 ball stream, so older runs draw the same). */
    public final long arenaSeed;

    // Truth history ring (sim time ns and the HISTORY_FIELDS values).
    private final long[] histNs = new long[HISTORY];
    private final double[] hist = new double[HISTORY * HISTORY_FIELDS];
    private int histHead = -1;
    private int histCount;

    // Scripted events, in time order.
    private final long[] eventNs = new long[MAX_EVENTS];
    private final Runnable[] events = new Runnable[MAX_EVENTS];
    private int eventCount;
    private int eventNext;

    // A hand on the robot: robot-frame velocity and turn rate, time left, and whether the pods are off the tiles.
    private double handFwd;
    private double handLeft;
    private double handOmega;
    private double handLeftS;
    private boolean handCarried;
    /** The hand brings the robot back: the same motion reversed for the time it ran ({@link #handAndBack}). */
    private boolean handBack;
    private boolean handReturning;
    private double handRanS;
    private double turretSlewLeftS;
    private double turretSlewSign = 1.0;
    // A bump: time left and the IMU tilt.
    private double bumpLeftS;
    private double bumpTiltRad;
    /** Truth: the hand or a bump is acting now. */
    boolean disturbed;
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
        // the gearmotors' rated speeds are at their gearbox output, where the encoder counts 103.8 (3.7:1) and 145.1
        // (5.2:1) per turn: the same free counts per second the robot's jam watch expects (Indexer and Intake)
        indexer = new RollerPlant(QbConfig.Indexer.MOTOR_FREE_RAD_PER_S, 103.8, 0.05, 9.2);
        gate = new RollerPlant(StrictMath.toRadians(300.0), 0.0, 0.03, 0.0);
        intake = new RollerPlant(QbConfig.Intake.MOTOR_FREE_RAD_PER_S, 145.1, 0.05, 9.2);
        escapement = new ServoPlant(new SimNoise(root.split()), 0.0, StrictMath.toRadians(355.0),
                StrictMath.toRadians(300.0), 0.04, 0.0, spread ? 0.005 : 0.0);
        shovel = new ShovelPlant(new SimNoise(root.split()), options.shovelChannels);
        walls = new WallRays(new SimNoise(root.split()), spread);
        battery = new BatteryPlant(new SimNoise(root.split()), spread);
        // M3 streams, split after every M1 one so the M1 plants draw the same numbers.
        pinpointReads = new SimNoise(root.split());
        long cameraSeed = root.split().nextLong();
        hives = new HivePlant(options.redHiveAudUp, options.blueHiveAudUp);
        if (options.fieldBlockers) {
            blockers = new FieldBlockers().addFieldElements();
            walls.blockers = blockers;
        }
        tagCamera = options.tags ? new TagCamera(this, cameraSeed) : null;
        // M5 stream, split after every M1 to M4 one.
        long ballSeed = root.split().nextLong();
        balls = options.balls ? new BallWorld(ballSeed, new BallRobot(), hives, options.alliance, options.ballTruth,
                spread) : null;
        // AUTONOMY stream, split after every M1 to M5 one.
        arenaSeed = root.split().nextLong();
        if (options.pinpointScaleError != 0.0) {
            pinpointScaleErrorApply(options.pinpointScaleError);
        }
        imu.scaleError = options.imuScaleError;
        commands = new SimCommand[]{drive.power[0], drive.power[1], drive.power[2], drive.power[3], drive.brake,
                turret.power, flywheel.power, hood.position, lift.power, indexer.power, gate.power, intake.power,
                escapement.position, shovel.position};
        chassis.place(options.startXM, options.startYM, options.startHeadingRad);
        imu.powerUp(options.startHeadingRad);
        walls.step(chassis, 0.0);
        record();
    }

    private void pinpointScaleErrorApply(double e) {
        pinpoint.scaleError(e);
    }

    private boolean partner;
    private double partnerXM;
    private double partnerYM;
    private double partnerHeadingRad;

    /** The blockers, created on first use (a scenario adds a ball or a partner robot). */
    FieldBlockers blockers() {
        if (blockers == null) {
            blockers = new FieldBlockers();
            walls.blockers = blockers;
        }
        return blockers;
    }

    /**
     * Runs {@code r} at sim time {@code atS} exactly (the physics step is cut to land on it). Events must be added in
     * time order, before the run passes their time.
     */
    public void at(double atS, Runnable r) {
        long ns = (long) StrictMath.rint(atS * 1e9);
        int i = eventCount++;
        eventNs[i] = ns;
        events[i] = r;
    }

    /**
     * A hand on the robot for {@code seconds}: the chassis moves at the robot-frame velocity ({@code fwd},
     * {@code left}, m/s) and turn rate ({@code omega}, rad/s) whatever the wheels do; {@code carried}: the pods are off
     * the tiles (they read nothing while the Pinpoint's gyro still turns).
     */
    public void hand(double fwd, double left, double omega, double seconds, boolean carried) {
        handFwd = fwd;
        handLeft = left;
        handOmega = omega;
        handLeftS = seconds;
        handCarried = carried;
        handBack = false;
        handReturning = false;
        handRanS = 0.0;
    }

    /**
     * A hand that moves the robot for {@code seconds / 2} and then back the same way for as long, so it ends on the spot
     * it started from (a driver's hands on the robot at the INIT confirm: it is jostled, then left where it was placed).
     */
    public void handAndBack(double fwd, double left, double omega, double seconds) {
        hand(fwd, left, omega, seconds / 2.0, false);
        handBack = true;
    }

    /** The turret slews at full power between its stops for {@code seconds}, overriding the robot's command. */
    public void turretSlew(double seconds) {
        turretSlewLeftS = seconds;
    }

    /**
     * The turret encoder loses its zero by {@code rad} (a skipped count burst or a hub encoder reset; LOCALIZATION.md
     * 18.2 fault runs): {@code TurretPlant.zeroLossRad} shifts the counts the robot reads.
     */
    public void turretZeroLoss(double rad) {
        turret.zeroLossRad += rad;
    }

    /** A bump: the pods are lifted for {@code seconds} and the hub IMU reads {@code tiltRad} of pitch meanwhile. */
    public void bump(double seconds, double tiltRad) {
        bumpLeftS = seconds;
        bumpTiltRad = tiltRad;
    }

    /**
     * The truth at sim time {@code tNs}, interpolated in the history (2 s): x, y, heading, turn rate, turret angle,
     * turret rate, lift height. Older than the history: the oldest sample; later than now: the newest.
     */
    void truthAt(long tNs, double[] out) {
        int newest = histHead;
        int oldest = (histHead - histCount + 1 + HISTORY) % HISTORY;
        if (tNs >= histNs[newest]) {
            copyHist(newest, out);
            return;
        }
        if (tNs <= histNs[oldest]) {
            copyHist(oldest, out);
            return;
        }
        int lo = 0;
        int hi = histCount - 1;                         // ages: index i = newest - i
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (histNs[(newest - mid + HISTORY) % HISTORY] > tNs) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        int a = (newest - hi + HISTORY) % HISTORY;      // at or before tNs
        int b = (newest - lo + HISTORY) % HISTORY;      // after tNs
        double u = (tNs - histNs[a]) / (double) (histNs[b] - histNs[a]);
        for (int f = 0; f < HISTORY_FIELDS; f++) {
            double va = hist[a * HISTORY_FIELDS + f];
            double vb = hist[b * HISTORY_FIELDS + f];
            out[f] = va + u * (vb - va);
        }
    }

    private void copyHist(int i, double[] out) {
        System.arraycopy(hist, i * HISTORY_FIELDS, out, 0, HISTORY_FIELDS);
    }

    private void record() {
        histHead = (histHead + 1) % HISTORY;
        if (histCount < HISTORY) {
            histCount++;
        }
        histNs[histHead] = tNs;
        int o = histHead * HISTORY_FIELDS;
        hist[o] = chassis.xM;
        hist[o + 1] = chassis.yM;
        hist[o + 2] = chassis.headingRad;
        hist[o + 3] = chassis.omegaRadPerS;
        hist[o + 4] = turret.angleRad;
        hist[o + 5] = turret.rateRadPerS;
        hist[o + 6] = lift.posM;
    }

    /**
     * The team's INIT setup (PORT-MAP.md 6.3): the turret set by hand on its ZERO stop, where the INIT confirm reads it
     * ({@code TurretZero.confirmAtStop}); the plant otherwise starts at 0.
     */
    public void placeTurretAtZeroStop() {
        turret.placeAt(QbConfig.Turret.ZERO_STOP_RAD);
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
            fireEvents();
            long next = Math.min(tNs + STEP_NS, targetNs);
            for (SimCommand cmd : commands) {
                long at = cmd.pendingAtNs();
                if (at > tNs && at < next) {
                    next = at;
                }
            }
            if (eventNext < eventCount && eventNs[eventNext] > tNs && eventNs[eventNext] < next) {
                next = eventNs[eventNext];
            }
            double h = (next - tNs) * 1e-9;
            step(h);
            if (balls != null) {
                balls.step(h, next);
            }
            arena.step(this, h, next);
            tNs = next;
            steps++;
            record();
        }
        landCommands();
        fireEvents();
    }

    private void fireEvents() {
        while (eventNext < eventCount && eventNs[eventNext] <= tNs) {
            events[eventNext++].run();
        }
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
        boolean handOn = handLeftS > 0.0;
        boolean bumpOn = bumpLeftS > 0.0;
        disturbed = handOn || bumpOn;
        if (handOn) {
            // The hand wins over the wheels: kinematic motion from the step's start.
            double c0 = StrictMath.cos(psi0);
            double s0 = StrictMath.sin(psi0);
            chassis.vxMps = c0 * handFwd - s0 * handLeft;
            chassis.vyMps = s0 * handFwd + c0 * handLeft;
            chassis.omegaRadPerS = handOmega;
            chassis.xM = x0 + chassis.vxMps * h;
            chassis.yM = y0 + chassis.vyMps * h;
            chassis.headingRad = psi0 + handOmega * h;
            handLeftS -= h;
            handRanS += h;
            if (handLeftS <= 1e-12 && handBack) {
                // and back: the same steps reversed (the robot ends where the hand found it)
                handBack = false;
                handReturning = true;
                handFwd = -handFwd;
                handLeft = -handLeft;
                handOmega = -handOmega;
                handLeftS = handRanS;
                handRanS = 0.0;
            } else if (handLeftS <= 1e-12) {
                handLeftS = 0.0;
                if (handCarried || handReturning) {
                    handReturning = false;
                    // Set down: the robot rests where the hand left it.
                    chassis.vxMps = 0.0;
                    chassis.vyMps = 0.0;
                    chassis.omegaRadPerS = 0.0;
                }
            }
        }
        if (disturbed || pinpoint.podsLifted) {
            pinpoint.podsLifted = (handOn && handCarried) || bumpOn;
        }
        if (bumpOn) {
            imu.tiltPitchRad = bumpTiltRad;
            bumpLeftS -= h;
        } else if (imu.tiltPitchRad != 0.0) {
            imu.tiltPitchRad = 0.0;
        }
        double dx = chassis.xM - x0;
        double dy = chassis.yM - y0;
        double dPsi = chassis.headingRad - psi0;
        double mid = psi0 + dPsi / 2.0;
        double c = StrictMath.cos(mid);
        double s = StrictMath.sin(mid);
        pinpoint.step(c * dx + s * dy, -s * dx + c * dy, dPsi, chassis.omegaRadPerS, h);
        imu.step(chassis, h);
        if (turretSlewLeftS > 0.0) {
            // A full-speed slew between the stops whatever the robot asks (TEST-PLAN.md 6.13 "turret slewing").
            if (turret.angleRad > turret.stopRad - 0.05) {
                turretSlewSign = -1.0;
            } else if (turret.angleRad < -turret.stopRad + 0.05) {
                turretSlewSign = 1.0;
            }
            turret.power.value = turretSlewSign;
            turretSlewLeftS -= h;
        }
        turret.step(h);
        flywheel.step(v, h);
        hood.step(h);
        lift.step(v, h);
        indexer.step(v, h);
        gate.step(v, h);
        intake.step(v, h);
        escapement.step(h);
        shovel.step(h);
        walls.step(chassis, h);
        battery.step(nowS() + h, drive.currentA + flywheel.currentA + lift.currentA + indexer.currentA
                + intake.currentA);
    }

    /** A free-standing pair of HIVEs for the ball-world tests ({@code sim/ball}): the starting states, no scheduled tip. */
    public static org.firstinspires.ftc.teamcode.sim.ball.Hives hivesForTest(boolean redAudUp, boolean blueAudUp) {
        return new HivePlant(redAudUp, blueAudUp);
    }

    /** The ball world (null with balls off). */
    public BallWorld balls() {
        return balls;
    }

    /** The HIVEs (tilt states, TIPs, CELL contents); the sim view reads them, robot code never does. */
    public org.firstinspires.ftc.teamcode.sim.ball.Hives hives() {
        return hives;
    }

    /**
     * A forced TIP of {@code hive} ({@code Hives.RED} or {@code BLUE}) starting at {@code atNs} of sim time, as a
     * scenario hook (SIM-3D-DESIGN 10.4); TIPs must be added in time order. Changes no CELL contents.
     */
    public void forceTip(int hive, long atNs) {
        hives.tip(hive, atNs);
    }

    /** The true hood angle (rad, the hood plant's own convention) [VERIFY it is the CAD hood angle]. */
    public double hoodRad() {
        return hood.angleRad;
    }

    // ---- M5 scenario hooks (sim/teleop): faults and truth reads; robot code never calls them

    /** The Expansion Hub's RS-485 cable pulled: every EH call times out until {@link #ehRestored()} (TEST-PLAN.md 6.7). */
    public void ehPulled() {
        hubLink.eh = HubLinkPlant.Mode.TIMEOUT;
    }

    /** The EH answers again. */
    public void ehRestored() {
        hubLink.eh = HubLinkPlant.Mode.FRESH;
    }

    /** True while the EH answers. */
    public boolean ehFresh() {
        return hubLink.ehFresh();
    }

    /** EH calls made while the link was down (a loop that adds to it is an EH probe loop). */
    public long ehDownCalls() {
        return hubLink.downCalls;
    }

    /** A partner robot standing at (x, y, heading): it blocks the wall cones and the camera (not the chassis). */
    public void partnerRobot(double xM, double yM, double headingRad) {
        blockers().addRobot(xM, yM, headingRad);
        partner = true;
        partnerXM = xM;
        partnerYM = yM;
        partnerHeadingRad = headingRad;
    }

    /**
     * The partner robot's pose (x, y m, heading rad, frame F) into {@code out}; false (and {@code out} untouched) when
     * the run has no partner. A scenario's partner stands still today (SIM-3D-DESIGN 3.3, {@code Sim/Partner/Pose}).
     */
    public boolean partnerPose(double[] out) {
        if (!partner) {
            return false;
        }
        out[0] = partnerXM;
        out[1] = partnerYM;
        out[2] = partnerHeadingRad;
        return true;
    }

    /** The commanded powers the plants hold now (-1 to 1). */
    public double liftPower() {
        return lift.power.value;
    }

    public double flywheelPower() {
        return flywheel.power.value;
    }

    public double indexerPower() {
        return indexer.power.value;
    }

    public double intakePower() {
        return intake.power.value;
    }

    public double gatePower() {
        return gate.power.value;
    }

    public double turretPower() {
        return turret.power.value;
    }

    /** True lift height (m), flywheel main-shaft speed (rad/s), and turret angle (rad). */
    public double liftM() {
        return lift.posM;
    }

    public double flywheelMainRadPerS() {
        return flywheel.mainRadPerS();
    }

    public double turretRad() {
        return turret.angleRad;
    }

    /** The shovel bail angle, deg (0 INSERT, 180 STOW) [VERIFY SHOVEL-v2]. */
    public double shovelAlphaDeg() {
        return shovel.alphaDeg();
    }

    /** The robot's truth as the ball world reads it (M5). */
    private final class BallRobot implements RobotTruth {
        @Override public double xM() {
            return chassis.xM;
        }

        @Override public double yM() {
            return chassis.yM;
        }

        @Override public double headingRad() {
            return chassis.headingRad;
        }

        @Override public double vxMps() {
            return chassis.vxMps;
        }

        @Override public double vyMps() {
            return chassis.vyMps;
        }

        @Override public double omegaRadPerS() {
            return chassis.omegaRadPerS;
        }

        @Override public double intakeSurfaceMps() {
            return intake.rateRadPerS / intake.freeRadPerS * QbConfig.Intake.ROLLER_SURFACE_SPEED_MPS;
        }

        @Override public double indexerSurfaceMps() {
            return indexer.rateRadPerS / indexer.freeRadPerS * QbConfig.Indexer.BALL_SPEED_MPS;
        }

        @Override public double gatePower() {
            return gate.power.value;
        }

        @Override public double flywheelMainRadPerS() {
            return flywheel.mainRadPerS();
        }

        @Override public void flywheelAfterLaunch(double mainRadPerS) {
            flywheel.ballLeft(mainRadPerS);
        }

        @Override public double turretRad() {
            return turret.angleRad;
        }

        @Override public double turretRateRadPerS() {
            return turret.rateRadPerS;
        }

        @Override public double hoodRad() {
            return hood.angleRad;
        }

        @Override public double liftM() {
            return lift.posM;
        }

        @Override public double shovelAlphaDeg() {
            return shovel.alphaDeg();
        }

        @Override public void rollerLoads(double intakeLoad, boolean intakeJam, double indexerLoad, boolean indexerJam) {
            intake.loadFrac = intakeLoad;
            intake.jammed = intakeJam;
            indexer.loadFrac = indexerLoad;
            indexer.jammed = indexerJam;
        }

        @Override public boolean anyPowered() {
            for (int i = 0; i < 4; i++) {
                if (drive.power[i].value != 0.0) {
                    return true;
                }
            }
            return turret.power.value != 0.0 || flywheel.power.value != 0.0 || lift.power.value != 0.0
                    || indexer.power.value != 0.0 || gate.power.value != 0.0 || intake.power.value != 0.0
                    || shovel.alphaRateDegPerS != 0.0 && shovel.powered();
        }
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
        h = mix(h, shovel.hashAngleRad());
        h = mix(h, battery.volts);
        if (balls != null) {
            h = mix(h, balls.hash());
        }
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
