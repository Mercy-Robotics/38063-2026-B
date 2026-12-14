package org.firstinspires.ftc.teamcode.logging;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;

/**
 * Scripted loops for the logging and replay tests: a typical busy TeleOp loop (driving, turret tracking, flywheel at
 * speed, intake running, two tags in view, every wall sensor reading, sticks moving) from a seeded random source, and a
 * memory-backed log (ring plus writer pumped inline).
 */
public final class LogFixtures {
    private LogFixtures() {
    }

    /** 20 ms loops. */
    public static final long LOOP_NS = 20_000_000L;

    /** Fills a loop context for loop {@code i} on a 20 ms period from {@code startNs}. */
    public static void context(LoopContext ctx, long i, long startNs) {
        ctx.nowNs = startNs + i * LOOP_NS;
        ctx.loopIndex = i;
        ctx.lastLoopS = ctx.tS;
        ctx.tS = i * (LOOP_NS / 1e9);
        ctx.dtS = i == 0 ? 0 : LOOP_NS / 1e9;
        ctx.dtCappedS = ctx.dtS;
        ctx.reseed = i == 0;
        ctx.longGap = false;
    }

    /** One typical busy loop: every changing sensor changes as it would on the robot. */
    public static void busy(Inputs in, Outputs out, long i, SplittableRandom rng) {
        long ns = 1_000_000_000L + i * LOOP_NS;
        double t = i * 0.02;
        in.hub.chBulkOk = true;
        in.hub.ehBulkOk = true;
        in.hub.batteryV = 12.6 - 0.4 * rng.nextDouble();
        in.hub.batteryFresh = i % 10 == 0;
        in.hub.sampleNs = ns;
        in.hub.ehSampleNs = ns + 900_000;
        in.drive.connected = true;
        in.odometry.connected = true;
        in.odometry.status = OdometryInputs.Status.READY;
        in.odometry.deviceHz = 1500 + rng.nextDouble();
        in.odometry.xMm = 1000 * StrictMath.sin(t);
        in.odometry.yMm = 800 * StrictMath.cos(t);
        in.odometry.headingRad = 0.3 * t;
        in.odometry.vxMmPerS = 1000 * StrictMath.cos(t);
        in.odometry.vyMmPerS = -800 * StrictMath.sin(t);
        in.odometry.omegaRadPerS = 0.3;
        in.odometry.sampleNs = ns + 200_000;
        in.odometry.xPodTicks = (int) (in.odometry.xMm * 19.9);
        in.odometry.yPodTicks = (int) (in.odometry.yMm * 19.9);
        in.odometry.deviceVersion = 3;
        in.odometry.readNs = 410_000 + rng.nextInt(20_000);
        in.imu.connected = true;
        in.imu.fresh = i % 25 == 0;
        in.imu.yawRad = 0.3 * t + 0.001 * rng.nextDouble();
        in.imu.pitchRad = 0.001 * rng.nextDouble();
        in.imu.rollRad = 0.001 * rng.nextDouble();
        in.imu.yawRateRadPerS = 0.3 + 0.01 * rng.nextDouble();
        in.imu.quatW = StrictMath.cos(in.imu.yawRad / 2);
        in.imu.quatZ = StrictMath.sin(in.imu.yawRad / 2);
        in.imu.sampleNs = ns + 300_000;
        in.turret.connected = true;
        in.turret.rawCounts = 5000 + (long) (2000 * StrictMath.sin(t));
        in.turret.rawCountsPerS = 2000 * StrictMath.cos(t);
        in.turret.sampleNs = ns;
        in.shooter.connected = true;
        in.shooter.wheelCounts += 560;
        in.shooter.wheelCountsPerS = 28000 + 50 * rng.nextDouble();
        in.shooter.hoodFeedbackV = 1.65 + 0.002 * rng.nextDouble();
        in.shooter.sampleNs = ns + 900_000;
        in.lift.connected = true;
        in.lift.rawCounts = 12;
        in.lift.sampleNs = ns + 900_000;
        in.indexer.connected = true;
        in.indexer.rollerCounts += 40;
        in.indexer.rollerCountsPerS = 2000 + 10 * rng.nextDouble();
        in.indexer.s1Fresh = i % 2 == 0;
        in.indexer.s1Red = 120 + rng.nextInt(4);
        in.indexer.s1Green = 200 + rng.nextInt(4);
        in.indexer.s1Blue = 90 + rng.nextInt(4);
        in.indexer.s1Alpha = 400 + rng.nextInt(4);
        in.indexer.s1DistMm = 40 + rng.nextDouble();
        in.indexer.s1ReadNs = 1_100_000 + rng.nextInt(50_000);
        in.indexer.sampleNs = ns + 900_000;
        in.intake.connected = true;
        in.intake.rollerCounts += 90;
        in.intake.rollerCountsPerS = 4500 + 20 * rng.nextDouble();
        in.intake.visorFeedbackV = 2.1 + 0.002 * rng.nextDouble();
        in.intake.s3V = 0.4 + 0.01 * rng.nextDouble();
        in.intake.sampleNs = ns;
        in.shovel.connected = true;
        in.shovel.feedbackV[0] = 0.8 + 0.002 * rng.nextDouble();
        in.shovel.sampleNs = ns + 900_000;
        for (int f = 0; f < 4; f++) {
            in.walls.connected[f] = true;
            in.walls.fresh[f] = true;
            in.walls.raw[f] = 0.5 + 0.1 * f + 0.003 * rng.nextDouble();
            in.walls.sampleNs[f] = ns + 100_000 * f;
        }
        in.walls.frontReadNs = 900_000 + rng.nextInt(30_000);
        in.limelight.connected = true;
        in.limelight.valid = true;
        in.limelight.frameKey = i / 2;
        in.limelight.hubStampNs = ns - 30_000_000;
        in.limelight.stalenessMs = 12 + rng.nextDouble();
        in.limelight.captureLatencyMs = 25 + rng.nextDouble();
        in.limelight.targetingLatencyMs = 8 + rng.nextDouble();
        in.limelight.readNs = 150_000 + rng.nextInt(10_000);
        in.limelight.tagCount = 2;
        for (int k = 0; k < 2; k++) {
            in.limelight.tagId[k] = 20 + k;
            in.limelight.txDeg[k] = 5 * StrictMath.sin(t) + k;
            in.limelight.tyDeg[k] = 3 + 0.1 * k;
            in.limelight.txNcDeg[k] = in.limelight.txDeg[k] + 0.01;
            in.limelight.tyNcDeg[k] = in.limelight.tyDeg[k] + 0.01;
            in.limelight.taPct[k] = 1.2;
            for (int c = 0; c < 4; c++) {
                in.limelight.cornerX[4 * k + c] = 300 + 10 * c + in.limelight.txDeg[k];
                in.limelight.cornerY[4 * k + c] = 200 + 10 * c;
            }
        }
        in.gamepad.connected[0] = true;
        in.gamepad.leftX[0] = StrictMath.sin(t);
        in.gamepad.leftY[0] = StrictMath.cos(t);
        in.gamepad.rightX[0] = 0.2 * StrictMath.sin(3 * t);
        in.gamepad.buttons[0] = (int) (i / 25) % 2;
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        in.timing.readToWriteS = 0.009;
        in.timing.loopPeriodS = 0.02;

        out.drive.setAll(0.5 * StrictMath.sin(t), 0.5 * StrictMath.cos(t), 0.4, 0.3 * StrictMath.sin(t),
                DriveOutputs.Source.STICKS);
        out.turret.power = 0.3 * StrictMath.cos(t);
        out.shooter.wheelPower = 0.82;
        out.shooter.hoodCommanded = true;
        out.shooter.hoodPos = 0.45;
        out.intake.rollerPower = 1.0;
        out.indexer.rollerPower = 0.6;
        out.led.pos = 0.5;
    }

    /** A memory-backed log: ring, inline writer (pumped by {@link #pump()}), and the bytes written. */
    public static final class MemoryLog {
        public final ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        public final LogSchema schema;
        public final LogMetadata meta;
        public final ByteRing ring;
        public final LogWriterThread writer;
        public final Alerts alerts = new Alerts();
        public final InputLog log;
        public boolean failWrites;
        /** Bytes a discarding log threw away (allocation tests). */
        public long discarded;

        public MemoryLog(LogMetadata.World world, int ringBytes) {
            this(world, ringBytes, false);
        }

        /** {@code discard}: count the bytes instead of keeping them (no sink growth, for allocation tests). */
        public MemoryLog(LogMetadata.World world, int ringBytes, boolean discard) {
            schema = LogSchema.standard(world);
            meta = LogMetadata.builder().world(world).mode("test").seed(1).build();
            ring = new ByteRing(ringBytes <= 0 ? schema.ringBytes() : ringBytes);
            writer = new LogWriterThread(ring, new LogWriterThread.Sink() {
                @Override
                public void write(byte[] b, int off, int n) throws IOException {
                    if (failWrites) {
                        throw new IOException("ENOSPC (no space left on device)");
                    }
                    if (discard) {
                        discarded += n;
                    } else {
                        bytes.write(b, off, n);
                    }
                }

                @Override
                public void sync() {
                }

                @Override
                public void close() {
                }
            }, null, () -> 0L, LogWriterThread.DEFAULT_SYNC_PERIOD_S);
            log = new InputLog(schema, meta, ring, writer, alerts);
            log.open();
        }

        public void pump() {
            writer.pump();
        }

        /** Stops the log, drains it, and returns the file. */
        public byte[] finish() {
            log.stop();
            writer.pump();
            return bytes.toByteArray();
        }
    }
}
