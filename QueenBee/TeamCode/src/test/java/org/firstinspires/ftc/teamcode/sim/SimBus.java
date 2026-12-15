package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.io.LinkWatch;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * What every sim IO shares (ARCHITECTURE.md 5.3 to 5.6, M1-PLAN.md 3.4 and 5.3): the {@link SimWorld}, the
 * {@link SimTiming} plan, and the world's {@link TxCounter}, plus the robot's own pure policies ({@link OutputCache},
 * {@link I2cSchedule}, {@link LinkWatch}, {@link SlowWriteQueue}), so the sim counts transactions by exactly the robot's
 * rules.
 *
 * <p>Every transaction goes through {@link #read} or a write helper: it is counted, charged in the timing plan, and
 * (for a read) the physics advances to the call's time before the plant is sampled; a write lands on the plant at its
 * own time.
 *
 * <p><b>The MANUAL bulk cache, exactly</b> (5.4, {@code ManualBulkCacheTest}): {@code HubIO.beginLoop} clears each
 * hub's cache; the first bulk-backed read after a clear makes one {@link TxKind#BULK} and snapshots every bulk value of
 * that hub; every bulk-backed read until the next clear returns the snapshot. With no clear, a read returns the last
 * snapshot (last loop's values) and costs nothing.
 */
final class SimBus {
    // Output channels (OutputCache), in a fixed order so the keep-alive round robin is the robot's.
    final int chFl;
    final int chBl;
    final int chFr;
    final int chBr;
    final int chTurretA;
    final int chTurretB;
    final int chHood;
    final int chGate;
    final int chVisor;
    final int chLed;
    final int chFlywheel;
    final int chLift;
    final int chIntake;
    final int chIndexer;
    final int[] chShovel;

    // Device ids (Faults; also the TxCounter device ids).
    final int devChHub;
    final int devEhHub;
    final int devPinpoint;
    final int devImu;
    final int devS1;
    final int devWallFront;
    final int devBattery;

    final SimWorld world;
    final SimTiming timing;
    final TxCounter tx = new TxCounter();
    final Faults faults = new Faults();
    final OutputCache cache;
    final I2cSchedule schedule = new I2cSchedule();
    final LinkWatch link;
    final SlowWriteQueue slow;

    /** Set by the odometry and IMU sim IOs: what a queued slow write does to the plant. */
    SlowWriteQueue.Executor slowEffects = (kind, device, arg, value) -> {
    };

    // MANUAL bulk cache state.
    boolean chCleared;
    boolean ehCleared;
    final ChSnapshot ch = new ChSnapshot();
    final EhSnapshot eh = new EhSnapshot();
    long chBulkReads;
    long ehBulkReads;

    // Last loop's requests that pace this loop's reads.
    boolean frontArmed;
    boolean docking;
    boolean imuBurst;
    /** The last {@code ImuOutputs.fastHeading} (set by the IMU sim IO; the IMU slot every 5th loop). */
    boolean imuFast;
    boolean s1Enabled;

    /** A sim EH call that failed this loop (THROWING or TIMEOUT link), for the link watch. */
    boolean ehFailedThisLoop;

    SimBus(SimWorld world, SimTiming timing) {
        this.world = world;
        this.timing = timing;
        int shovelChannels = world.options.shovelChannels;
        cache = new OutputCache(tx, 16);
        devChHub = faults.register("controlHub");
        devEhHub = faults.register("expansionHub");
        devPinpoint = faults.register(Ports.PINPOINT);
        devImu = faults.register(Ports.IMU);
        devS1 = faults.register(Ports.S1_COLOR);
        devWallFront = faults.register(Ports.WALL_FRONT);
        devBattery = faults.register("battery");
        chFl = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.FRONT_LEFT));
        chBl = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.BACK_LEFT));
        chFr = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.FRONT_RIGHT));
        chBr = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.BACK_RIGHT));
        chTurretA = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.TURRET_A));
        chTurretB = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.TURRET_B));
        chHood = cache.register(OutputCache.HUB_CH, OutputCache.SERVO_THRESHOLD, faults.register(Ports.HOOD));
        chGate = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.GATE));
        chVisor = cache.register(OutputCache.HUB_CH, OutputCache.SERVO_THRESHOLD, faults.register(Ports.VISOR));
        chLed = cache.register(OutputCache.HUB_CH, OutputCache.SERVO_THRESHOLD, faults.register(Ports.LED));
        chFlywheel = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.FLYWHEEL));
        chLift = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.LIFT));
        chIntake = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.INTAKE));
        chIndexer = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, faults.register(Ports.INDEXER));
        chShovel = new int[shovelChannels];
        for (int i = 0; i < shovelChannels; i++) {
            chShovel[i] = cache.register(OutputCache.HUB_EH, OutputCache.SERVO_THRESHOLD,
                    faults.register(i == 0 ? Ports.SHOVEL : Ports.SHOVEL + "2"));
        }
        link = new LinkWatch(cache, this::requeueEhSetup);
        slow = new SlowWriteQueue(tx, this::executeSlow);
        requeueEhSetup();                       // INIT: the 4 current alerts and the EH modes, one per loop
    }

    /** The EH setup writes (re-queued on an EH return, ARCHITECTURE.md 7.2): modes and the 4 current alerts. */
    void requeueEhSetup() {
        int[] motors = {chFlywheel, chLift, chIntake, chIndexer};
        for (int m : motors) {
            slow.offer(SlowWriteQueue.Kind.CURRENT_ALERT, m, 0, FlywheelPlant.OVER_CURRENT_A);
        }
    }

    private void executeSlow(SlowWriteQueue.Kind kind, int device, int arg, double value) {
        long at = timing.charge(TxKind.SLOW_WRITE);
        world.advanceToNs(at);
        slowEffects.execute(kind, device, arg, value);
    }

    /** One read transaction: counted, charged, and the physics advanced to its time. Returns the call time. */
    long read(TxKind kind, int device) {
        tx.add(kind, device);
        long at = timing.charge(kind);
        world.advanceToNs(at);
        return at;
    }

    /** One EH read while the EH link is down: counted, costs the timeout (TIMEOUT mode), and fails. */
    long ehDownRead(TxKind kind, int device) {
        tx.add(kind, device);
        world.hubLink.downCalls++;
        long at = world.hubLink.eh == HubLinkPlant.Mode.TIMEOUT
                ? timing.chargeTimeout(world.hubLink.ehTimeoutMs) : timing.charge(kind);
        world.advanceToNs(at);
        ehFailedThisLoop = true;
        return at;
    }

    /**
     * Sends {@code value} on a channel if the robot's cache rules say so; returns the land time, or -1 when nothing
     * is sent. The first write of a loop starts the write phase (compute time first).
     */
    long write(int ch, double value) {
        if (!cache.shouldSend(ch, value)) {
            return -1L;
        }
        timing.writePhase();
        boolean ehDown = cache.hubOf(ch) == OutputCache.HUB_EH && !world.hubLink.ehFresh()
                && world.hubLink.eh != HubLinkPlant.Mode.FROZEN;
        if (ehDown) {
            world.hubLink.downCalls++;
            ehFailedThisLoop = true;
            if (world.hubLink.eh == HubLinkPlant.Mode.TIMEOUT) {
                timing.chargeTimeout(world.hubLink.ehTimeoutMs);
            } else {
                timing.charge(TxKind.WRITE);
            }
            return -1L;                          // the write never reaches the hub
        }
        return timing.charge(TxKind.WRITE);
    }

    /** The CH bulk snapshot, taking one BULK when the cache was cleared this loop. */
    ChSnapshot ch() {
        if (chCleared) {
            chCleared = false;
            read(TxKind.BULK, devChHub);
            ch.take(world);
            chBulkReads++;
        }
        return ch;
    }

    /**
     * The EH bulk snapshot: one BULK when cleared this loop and the link is usable. While quarantined no EH read is
     * made (the probe is the hub IO's); a FROZEN link returns the old snapshot bit for bit; THROWING or TIMEOUT fail.
     */
    EhSnapshot eh() {
        if (ehCleared) {
            ehCleared = false;
            if (link.ehLost()) {
                return eh;
            }
            switch (world.hubLink.eh) {
                case FRESH:
                    read(TxKind.BULK, devEhHub);
                    eh.take(world);
                    eh.ok = true;
                    ehBulkReads++;
                    break;
                case FROZEN:
                    read(TxKind.BULK, devEhHub);
                    eh.ok = true;               // the SDK returns data; it is just old
                    ehBulkReads++;
                    break;
                default:
                    ehDownRead(TxKind.BULK, devEhHub);
                    eh.ok = false;
                    break;
            }
        }
        return eh;
    }

    /** Control Hub bulk values (ARCHITECTURE.md 5.3 table). */
    static final class ChSnapshot {
        long turretCounts;
        double turretCountsPerS;
        double hoodV;
        double visorV;
        double s3V;
        double wallLeftV;
        boolean s2Blocked;
        long sampleNs;

        void take(SimWorld w) {
            turretCounts = w.turret.rawCounts;
            turretCountsPerS = w.turret.rawCountsPerS;
            hoodV = w.hood.feedbackV;
            visorV = w.visor.feedbackV;
            s3V = 0.0;                          // no balls until M5
            wallLeftV = WallVolts.of(w.walls.reportedM[WallRays.LEFT]);
            s2Blocked = false;
            sampleNs = w.nowNs();
        }
    }

    /** Expansion Hub bulk values (ARCHITECTURE.md 5.3 table). */
    static final class EhSnapshot {
        boolean ok = true;
        long flywheelCounts;
        double flywheelCountsPerS;
        boolean flywheelOverCurrent;
        long liftCounts;
        double liftCountsPerS;
        boolean liftOverCurrent;
        long intakeCounts;
        double intakeCountsPerS;
        long indexerCounts;
        double indexerCountsPerS;
        final double[] shovelV = new double[2];
        double wallRightV;
        double wallRearV;
        long sampleNs;

        void take(SimWorld w) {
            flywheelCounts = w.flywheel.counts;
            flywheelCountsPerS = w.flywheel.countsPerS;
            flywheelOverCurrent = w.flywheel.overCurrent;
            liftCounts = w.lift.counts;
            liftCountsPerS = w.lift.countsPerS;
            liftOverCurrent = w.lift.overCurrent;
            intakeCounts = w.intake.counts;
            intakeCountsPerS = w.intake.countsPerS;
            indexerCounts = w.indexer.counts;
            indexerCountsPerS = w.indexer.countsPerS;
            shovelV[0] = w.shovel.feedbackV[0];
            shovelV[1] = w.shovel.feedbackV[1];
            wallRightV = WallVolts.of(w.walls.reportedM[WallRays.RIGHT]);
            wallRearV = WallVolts.of(w.walls.reportedM[WallRays.REAR]);
            sampleNs = w.nowNs();
        }

        /** Every EH value folded into one number (the link watch's frozen-data check). */
        long fingerprint() {
            long h = 17L;
            h = 31L * h + flywheelCounts;
            h = 31L * h + Double.doubleToRawLongBits(flywheelCountsPerS);
            h = 31L * h + liftCounts;
            h = 31L * h + Double.doubleToRawLongBits(liftCountsPerS);
            h = 31L * h + intakeCounts;
            h = 31L * h + indexerCounts;
            h = 31L * h + Double.doubleToRawLongBits(shovelV[0]);
            h = 31L * h + Double.doubleToRawLongBits(shovelV[1]);
            h = 31L * h + Double.doubleToRawLongBits(wallRightV);
            h = 31L * h + Double.doubleToRawLongBits(wallRearV);
            return h;
        }
    }

    /** The goBILDA analog laser's output: 0 to 3.3 V over 0 to 3.3 m [est until FL-08]; a dropout reads 0 V. */
    static final class WallVolts {
        static final double V_PER_M = 1.0;
        static final double FULL_V = 3.3;

        private WallVolts() {
        }

        static double of(double rangeM) {
            if (Double.isNaN(rangeM)) {
                return 0.0;
            }
            return Math.max(0.0, Math.min(FULL_V, rangeM * V_PER_M));
        }
    }
}
