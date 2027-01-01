package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Test;

import java.util.SplittableRandom;

/**
 * Pinpoint plant faults: slip, lifted pods, loss, restart, failed reads per firmware and CRC, scale error, and gyro
 * zero.
 */
public class PinpointFaultPlantTest {
    private static final double H = 0.002;

    private static PinpointPlant plant() {
        return new PinpointPlant(new SimNoise(new SplittableRandom(5)), false, true);
    }

    /** Steps the plant still until the power-up zero ends. */
    private static void ready(PinpointPlant p) {
        for (int i = 0; i < 200 && p.status != PinpointPlant.Status.READY; i++) {
            p.step(0.0, 0.0, 0.0, H);
        }
        assertEquals(PinpointPlant.Status.READY, p.status);
    }

    @Test
    public void aStillRobotsHeadingDriftsAsStated() {
        double sum = 0.0;
        int n = 300;
        for (int seed = 0; seed < n; seed++) {
            PinpointPlant p = new PinpointPlant(new SimNoise(new SplittableRandom(seed)), true, true);
            for (int i = 0; i < 6000; i++) {
                p.step(0.0, 0.0, 0.0, 0.01);
            }
            sum += p.headingRad * p.headingRad;
        }
        double rms = StrictMath.toDegrees(StrictMath.sqrt(sum / n));
        // the walk's 0.3 deg and the white noise's 0.02 deg/sqrt(s), together over a minute
        assertEquals(StrictMath.sqrt(0.3 * 0.3 + 0.02 * 0.02 * 60.0), rms, 0.06);
    }

    @Test
    public void theGyroSensesATurnThePodsDoNotDrive() {
        PinpointPlant p = plant();
        ready(p);
        // a contact or a hand turns the robot: only the turn this step is known, not a commanded rate
        for (int i = 0; i < 500; i++) {
            p.step(0.0, 0.0, StrictMath.toRadians(0.02), H);
        }
        assertEquals(10.0, StrictMath.toDegrees(p.headingRad), 0.3);
    }

    @Test
    public void slipStepsTheDevicePoseOnly() {
        PinpointPlant p = plant();
        ready(p);
        p.injectSlip(40.0, -20.0, StrictMath.toRadians(3.0));
        assertEquals(40.0, p.xMm, 1e-12);
        assertEquals(-20.0, p.yMm, 1e-12);
        assertEquals(3.0, StrictMath.toDegrees(p.headingRad), 1e-9);
        long ticks = p.xTicks;
        p.step(0.0, 0.0, 0.0, H);
        assertEquals("no pod motion from a slip", ticks, p.xTicks);
        assertEquals(40.0, p.xMm, 1e-9);
    }

    @Test
    public void liftedPodsReadNothingWhileTheGyroTurns() {
        PinpointPlant p = plant();
        ready(p);
        p.podsLifted = true;
        double w = StrictMath.toRadians(20.0);
        for (int i = 0; i < 100; i++) {
            p.step(0.001, 0.0, w * H, H);
        }
        assertEquals("lifted pods count nothing", 0L, p.xTicks);
        assertEquals(0L, p.yTicks);
        assertEquals("the device gyro still turns", 4.0, StrictMath.toDegrees(p.headingRad), 0.01);
        p.podsLifted = false;
        for (int i = 0; i < 100; i++) {
            p.step(0.001, 0.0, 0.0, H);
        }
        assertEquals(100.0 * PinpointPlant.COUNTS_PER_MM, p.xTicks, 2.0);
    }

    @Test
    public void scaleErrorStretchesBothPods() {
        PinpointPlant p = plant();
        ready(p);
        p.scaleError(0.01);
        for (int i = 0; i < 500; i++) {
            p.step(0.002, 0.0, 0.0, H);
        }
        assertEquals("1 m reads 1.01 m", 1010.0, p.xMm, 0.1);
    }

    @Test
    public void podHeadingFaultDriftsTheDeviceHeadingOnly() {
        PinpointPlant p = plant();
        ready(p);
        p.headingFaultRadPerS = StrictMath.toRadians(2.0);
        for (int i = 0; i < 500; i++) {
            p.step(0.0, 0.0, 0.0, H);
        }
        assertEquals("2 deg/s for 1 s", 2.0, StrictMath.toDegrees(p.headingRad), 1e-6);
        assertEquals("the pods are fine", 0L, p.xTicks);
        p.headingFaultRadPerS = 0.0;
        p.injectHeadingStep(StrictMath.toRadians(-5.0));
        assertEquals(-3.0, StrictMath.toDegrees(p.headingRad), 1e-6);
    }

    @Test
    public void gyroZeroBiasIsTheMeanTurnRateDuringTheZero() {
        PinpointPlant p = plant();
        ready(p);
        p.requestRecalibrate();
        double w = StrictMath.toRadians(30.0);
        while (p.status == PinpointPlant.Status.CALIBRATING) {
            p.step(0.0, 0.0, w * H, H);
        }
        assertEquals("the M1 model: bias = the mean true turn rate during the 0.25 s zero", w, p.gyroBiasRadPerS,
                1e-9);
        for (int i = 0; i < 500; i++) {
            p.step(0.0, 0.0, 0.0, H);
        }
        assertEquals("a still robot then reads -30 deg/s", -30.0, StrictMath.toDegrees(p.headingRad), 0.01);
    }

    @Test
    public void powerLossRestartsWithSettingsLostOrKept() {
        for (boolean keep : new boolean[]{false, true}) {
            PinpointPlant p = plant();
            ready(p);
            for (int i = 0; i < 100; i++) {
                p.step(0.002, 0.0, 0.0, H);
            }
            assertTrue(p.xMm > 150.0);
            p.injectLoss(0.5, true, keep);
            assertTrue(p.unreachable());
            assertEquals(PinpointPlant.Status.NOT_READY, p.status);
            double w = StrictMath.toRadians(10.0);
            int steps = 0;
            while (p.status != PinpointPlant.Status.CALIBRATING) {
                p.step(0.002, 0.0, w * H, H);
                steps++;
            }
            assertEquals("off for 0.5 s", 250, steps);
            assertFalse(p.unreachable());
            assertEquals("restart: pose 0", 0.0, p.xMm, 0.0);
            assertEquals(keep ? "settings kept" : "settings lost", !keep, p.settingsLost);
            assertEquals(1, p.restarts);
            while (p.status == PinpointPlant.Status.CALIBRATING) {
                p.step(0.002, 0.0, w * H, H);
            }
            assertEquals("the power-up zero bakes in the turn rate while it ran", w, p.gyroBiasRadPerS, 1e-9);
        }
    }

    // ---- Through the IO and the robot loop ----

    private static MatchRunner runner(SimWorld.Options o) {
        MatchRunner r = Scenarios.sticks(o.spread(false), SimTiming.Mode.IDEAL, new SimKineticPort());
        r.phase(MatchInputs.Phase.INIT);
        r.loops(25);
        assertEquals(OdometryInputs.Status.READY, r.robot.inputs().odometry.status);
        return r;
    }

    @Test
    public void linkLossReadsNotReadyWithFrozenValuesThenReturnsTheLivePose() {
        MatchRunner r = runner(new SimWorld.Options().seed(3));
        OdometryInputs in = r.robot.inputs().odometry;
        double x0 = in.xMm;
        r.world.pinpoint.injectLoss(1.0);
        r.world.hand(0.3, 0.0, 0.0, 0.5, false);
        r.loops(10);
        assertEquals(OdometryInputs.Status.NOT_READY, in.status);
        assertEquals("frozen values while lost", x0, in.xMm, 0.0);
        r.loops(45);
        assertEquals("back after 1 s", OdometryInputs.Status.READY, in.status);
        assertTrue("the device kept counting while the link was down: " + in.xMm, in.xMm - x0 > 140.0);
    }

    @Test
    public void failedReadsMapPerFirmwareAndCrcState() {
        for (int fw = 1; fw <= 4; fw++) {
            boolean crc = fw == 4;
            int version = Math.min(fw, 3);
            // PinpointSetup turns CRC on at firmware 3; the CRC-off case is a unit that ignores it.
            MatchRunner r = runner(new SimWorld.Options().seed(21).pinpointFirmware(version).pinpointCrcIgnored(!crc));
            if (crc) {
                r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_CRC);
            }
            r.world.options.pinpointReadFailP = 0.5;
            r.world.hand(0.2, 0.0, StrictMath.toRadians(15.0), 3.0, false);
            OdometryInputs in = r.robot.inputs().odometry;
            double lastX = in.xMm;
            double lastH = in.headingRad;
            OdometryInputs.Status lastStatus = in.status;
            long failed = r.parts.odometry.failedReads;
            int seen = 0;
            for (int i = 0; i < 100; i++) {
                r.loop();
                boolean fail = r.parts.odometry.failedReads != failed;
                failed = r.parts.odometry.failedReads;
                if (fail) {
                    seen++;
                    String what = "fw " + version + (crc ? " CRC on" : " CRC off");
                    if (version >= 3 && crc) {
                        assertEquals(what, OdometryInputs.Status.FAULT_BAD_READ, in.status);
                        assertEquals(what + ": the old pose", lastX, in.xMm, 0.0);
                        assertEquals(lastH, in.headingRad, 0.0);
                    } else if (version >= 3) {
                        assertEquals(what, OdometryInputs.Status.NOT_READY, in.status);
                        assertEquals(what + ": zero bytes read as (0, 0, 0)", 0.0, in.xMm, 0.0);
                        assertEquals(0.0, in.yMm, 0.0);
                        assertEquals(0.0, in.headingRad, 0.0);
                    } else {
                        assertEquals(what + ": the old pose, silently", lastStatus, in.status);
                        assertEquals(lastX, in.xMm, 0.0);
                        assertEquals(lastH, in.headingRad, 0.0);
                    }
                }
                lastX = in.xMm;
                lastH = in.headingRad;
                lastStatus = in.status;
            }
            assertTrue("about half the reads fail: " + seen, seen > 30 && seen < 70);
            assertEquals(version, in.deviceVersion);
            assertEquals(crc, in.crcOn);
        }
    }

    @Test
    public void crcIsRefusedBelowFirmware3() {
        MatchRunner r = runner(new SimWorld.Options().seed(4).pinpointFirmware(2));
        r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_CRC);
        r.loop();
        assertFalse(r.robot.inputs().odometry.crcOn);
    }

    @Test
    public void landedResetsAndRecalibratesAreCounted() {
        MatchRunner r = runner(new SimWorld.Options().seed(6));
        assertEquals(0, r.parts.odometry.resetCount);
        r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_RESET_POS_AND_IMU);
        r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_RECALIBRATE_IMU);
        r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_READBACK);
        assertEquals(2, r.parts.odometry.resetCount);
        r.loop();
        assertEquals(OdometryInputs.Status.CALIBRATING, r.robot.inputs().odometry.status);
    }

    @Test
    public void restartInInitLosesTheSettingsAndTheReadBackShowsIt() {
        MatchRunner r = runner(new SimWorld.Options().seed(8));
        r.world.pinpoint.injectRestart(false);
        r.parts.odometry.execute(SlowWriteQueue.Kind.PINPOINT_READBACK);
        r.loop();
        OdometryInputs in = r.robot.inputs().odometry;
        assertEquals(0.0, in.readbackXOffsetMm, 0.0);
        assertEquals(0.0, in.readbackYOffsetMm, 0.0);
        r.loops(20);
        assertEquals(OdometryInputs.Status.READY, in.status);
    }
}
