package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.hardware.PedroDrivetrainShim;
import org.firstinspires.ftc.teamcode.io.hardware.PedroLocalizerShim;

/**
 * The Pedro spike rig (M1-PLAN.md 5.1): the real Pedro 3.0.1 follower through {@link PedroLocalizerShim} and
 * {@link PedroDrivetrainShim} on a {@link SimWorld}, with no hardware map and without the rest of {@code Robot}, so
 * the spike answers its questions about Pedro alone. The localizer is fed from the sim Pinpoint (device frame turned
 * into F by the start pose, as {@code OdometryOnlyPose} does); the four wheel powers land 5 ms into each 20 ms loop.
 * The follower always gets {@code update(dt)} with the loop's own dt, never {@code update()}.
 *
 * <p>A {@link Pacer} runs between loops: the time-source test makes it sleep on the wall clock, which must not change
 * a single output bit (verdict V1).
 */
public final class PedroRig {
    /** Something to do between loops (a test-only wall-clock sleep). */
    public interface Pacer {
        void between(int loop);
    }

    /** No pacing: loops run back to back. */
    public static final Pacer NONE = loop -> {
    };

    public static final long LOOP_NS = 20_000_000L;
    public static final long WRITE_AT_NS = 5_000_000L;

    public final SimWorld world;
    public final PedroLocalizerShim localizer = new PedroLocalizerShim();
    public final PedroDrivetrainShim drivetrain = new PedroDrivetrainShim();
    public final Follower follower;
    private long loopStartNs;

    public PedroRig(SimWorld.Options options) {
        this(options, PedroBridge.foresightConfig());
    }

    public PedroRig(SimWorld.Options options, ForesightConfig config) {
        world = new SimWorld(options);
        follower = PedroBridge.newFollower(localizer, drivetrain, config);
        world.advanceToNs(300_000_000L);                // past the Pinpoint's power-up calibration
        loopStartNs = world.nowNs();
    }

    /** Copies the sim Pinpoint's reading into Pedro's localizer (device frame to F through the start pose). */
    public void feed() {
        PinpointPlant p = world.pinpoint;
        double h0 = world.options.startHeadingRad;
        double c = StrictMath.cos(h0);
        double s = StrictMath.sin(h0);
        double x = world.options.startXM + (c * p.xMm - s * p.yMm) / 1000.0;
        double y = world.options.startYM + (s * p.xMm + c * p.yMm) / 1000.0;
        double vx = (c * p.vxMmPerS - s * p.vyMmPerS) / 1000.0;
        double vy = (s * p.vxMmPerS + c * p.vyMmPerS) / 1000.0;
        localizer.set(x, y, h0 + p.headingRad, vx, vy, p.omegaRadPerS);
    }

    /** One 20 ms loop: feed, {@code update(dt)}, land the writes, advance the world. */
    public void loop() {
        feed();
        drivetrain.clearWritten();
        follower.update(LOOP_NS * 1e-9);
        for (int i = 0; i < 4; i++) {
            world.drive.power[i].schedule(drivetrain.power[i], loopStartNs + WRITE_AT_NS);
        }
        loopStartNs += LOOP_NS;
        world.advanceToNs(loopStartNs);
    }

    /** A Pedro pose (inches) from F meters. */
    public static Pose pose(double xM, double yM, double headingRad) {
        return new Pose(FieldFrames.toInches(xM), FieldFrames.toInches(yM), headingRad);
    }

    /** A straight Pedro path between two F poses (meters) with a linear heading. */
    public static Path line(double x0, double y0, double h0, double x1, double y1, double h1) {
        return Paths.line(pose(x0, y0, h0), pose(x1, y1, h1)).linear(h0, h1);
    }

    /**
     * Runs {@code loops} loops of one path from the start pose, recording each loop's four powers (raw bits) and
     * {@code isBusy()}.
     */
    public Trace run(Path path, int loops, Pacer pacer) {
        Trace t = new Trace(loops);
        follower.follow(path);
        for (int i = 0; i < loops; i++) {
            loop();
            for (int k = 0; k < 4; k++) {
                t.powerBits[i * 4 + k] = Double.doubleToRawLongBits(drivetrain.power[k]);
            }
            t.busy[i] = follower.isBusy();
            pacer.between(i);
        }
        t.endXM = world.chassis.xM;
        t.endYM = world.chassis.yM;
        t.endHeadingRad = world.chassis.headingRad;
        return t;
    }

    /** One run's outputs. */
    public static final class Trace {
        public final long[] powerBits;
        public final boolean[] busy;
        public double endXM;
        public double endYM;
        public double endHeadingRad;

        Trace(int loops) {
            powerBits = new long[loops * 4];
            busy = new boolean[loops];
        }

        /** The first loop whose powers differ from {@code o} bit for bit, or -1. */
        public int firstPowerDifference(Trace o) {
            for (int i = 0; i < powerBits.length; i++) {
                if (powerBits[i] != o.powerBits[i]) {
                    return i / 4;
                }
            }
            return -1;
        }

        /** The first loop whose {@code isBusy()} differs from {@code o}, or -1. */
        public int firstBusyDifference(Trace o) {
            for (int i = 0; i < busy.length; i++) {
                if (busy[i] != o.busy[i]) {
                    return i;
                }
            }
            return -1;
        }
    }
}
