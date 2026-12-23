package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;

/**
 * The shared trace builder of the SPIN tests (M3-PLAN.md 4): its own tunables root (the {@code QbTuning.Loc} names and
 * defaults the guards read, so the tests do not depend on a live static), and a {@link Trace}: a loop clock, the logged
 * Pinpoint and IMU inputs, the request outputs, the guards' signals, and a small Pinpoint device model that answers the
 * request pulses the way {@code OdometryIOHardware} and the device do (rising edge; a zero calibrates for 0.25 s, then
 * counts in {@code resetCount}; a read-back answers on the loop after the request).
 */
public final class SpinFixtures {
    private SpinFixtures() {
    }

    /**
     * A synthetic run: call {@link #step()} once per loop, then the guards. Truth is in the public fields; {@link #step()}
     * copies it (with the Pinpoint's gyro bias) into the logged inputs.
     */
    public static final class Trace {
        public final LoopContext ctx = new LoopContext();
        public final OdometryInputs odo = new OdometryInputs();
        public final ImuInputs imu = new ImuInputs();
        public final OdometryOutputs req = new OdometryOutputs();
        public final LocSignals sig = new LocSignals();
        public final double loopS;

        /** Truth: pose (m, rad), pod ticks, and the turn rate (rad/s). */
        public double xM;
        public double yM;
        public double headingRad;
        public int xTicks;
        public int yTicks;
        public double turnRadPerS;
        public double vxMps;
        public double vyMps;
        /** The status the device reports when it is not calibrating (a test may also change the logged one). */
        public OdometryInputs.Status status = OdometryInputs.Status.READY;
        /** The Pinpoint's heading error (rad) and its gyro bias (rad/s, set by each zero: minus the turn rate then). */
        public double pinpointErrRad;
        public double pinpointBiasRadPerS;
        /** The bias every zero leaves (rad/s); NaN = the physics (minus the turn rate at the zero). */
        public double biasAfterZero = Double.NaN;
        /** The IMU's own yaw offset (rad, nonzero so "exactly 0" stays a fault) and its drift (rad/s). */
        public double imuOffsetRad = 0.3;
        public double imuDriftRadPerS;
        /** The IMU is read every this many loops (25 in INIT and TeleOp, 5 in AUTO, 1 in a burst). */
        public int imuEvery = 1;
        public boolean imuConnected = true;
        /** Freeze the IMU yaw at its last value. */
        public boolean imuFrozen;
        public double pitchRad;
        public double rollRad;

        /** The device model: true answers the request pulses. */
        public boolean device = true;
        /** The device's stored offsets (written by the settings write; read back). */
        public double deviceXOffsetMm;
        public double deviceYOffsetMm;
        /** Read-backs left that come back as 0 (a failed I2C read). */
        public int badReadbacks;
        /** Read-backs never come back. */
        public boolean readbackSilent;
        /** Loops each zero calibrates (NOT READY then READY). */
        public int calibrateLoops = 13;
        public int resets;
        public int recalibrations;
        public int settingsWrites;
        public int readbacks;
        public int crcRequests;

        /** The Pinpoint frame's origin in truth (moved by each {@code resetPosAndIMU}). */
        public double originXM;
        public double originYM;
        public double originHeadingRad;

        private boolean lastReset;
        private boolean lastRecal;
        private boolean lastWrite;
        private boolean lastReadback;
        private boolean lastCrc;
        private int calibrating;
        private boolean pendingPositionReset;
        private int readbackIn = -1;
        private double frozenYaw;
        private long imuSamples;

        public Trace() {
            this(0.02);
        }

        public Trace(double loopS) {
            this.loopS = loopS;
            odo.connected = true;
            odo.status = OdometryInputs.Status.READY;
            odo.deviceVersion = 3;
            odo.deviceHz = 1500;
            imu.quatW = 0.9;
            imu.quatZ = 0.1;
        }

        /** One loop: the device answers last loop's requests, time moves, truth moves, and the inputs are logged. */
        public Trace step() {
            deviceStep();
            ctx.loopIndex++;
            ctx.nowNs += (long) (loopS * 1e9);
            ctx.tS = ctx.nowNs * 1e-9;
            ctx.dtS = loopS;
            ctx.dtCappedS = loopS;
            sig.beginLoop();

            headingRad += turnRadPerS * loopS;
            pinpointErrRad += pinpointBiasRadPerS * loopS;
            odo.status = status;
            if (calibrating > 0) {
                calibrating--;
                odo.status = OdometryInputs.Status.CALIBRATING;
                if (calibrating == 0) {
                    odo.status = OdometryInputs.Status.READY;
                    landZero();
                }
            }
            odo.xMm = (xM - originXM) * 1000.0;
            odo.yMm = (yM - originYM) * 1000.0;
            odo.headingRad = headingRad - originHeadingRad + pinpointErrRad;
            odo.omegaRadPerS = turnRadPerS + pinpointBiasRadPerS;
            odo.vxMmPerS = vxMps * 1000.0;
            odo.vyMmPerS = vyMps * 1000.0;
            odo.xPodTicks = xTicks;
            odo.yPodTicks = yTicks;
            odo.sampleNs = ctx.nowNs;
            odo.readNs = ctx.nowNs;

            imu.connected = imuConnected;
            imu.fresh = imuConnected && ctx.loopIndex % imuEvery == 0;
            imu.burst = imu.fresh && imuEvery == 1;
            if (imu.fresh) {
                imuSamples++;
                double yaw = headingRad + imuOffsetRad + imuDriftRadPerS * ctx.tS;
                // a tiny dither so a live IMU never repeats a yaw to the bit (a repeat is the freeze signature)
                yaw += (imuSamples % 2 == 0 ? 1e-9 : -1e-9);
                if (imuFrozen) {
                    yaw = frozenYaw;
                } else {
                    frozenYaw = yaw;
                }
                imu.yawRad = yaw;
                imu.yawRateRadPerS = imuFrozen ? 0.0 : turnRadPerS;
                imu.pitchRad = pitchRad;
                imu.rollRad = rollRad;
                imu.sampleNs = ctx.nowNs;
                imu.readNs = ctx.nowNs;
            }
            return this;
        }

        /** {@code n} loops. */
        public Trace steps(int n) {
            for (int i = 0; i < n; i++) {
                step();
            }
            return this;
        }

        /** Moves the truth by (dx, dy) m, with pod ticks to match (about 20 ticks per mm, 4-bar pods). */
        public Trace move(double dxM, double dyM) {
            xM += dxM;
            yM += dyM;
            xTicks += (int) Math.round(dxM * 1000.0 * 19.89);
            yTicks += (int) Math.round(dyM * 1000.0 * 19.89);
            return this;
        }

        private void deviceStep() {
            if (!device) {
                return;
            }
            boolean reset = req.requestResetPosAndImu && !lastReset;
            boolean recal = req.requestRecalibrateImu && !lastRecal;
            boolean write = req.requestWriteSettings && !lastWrite;
            boolean readback = req.requestReadback && !lastReadback;
            boolean crc = req.requestCrc && !lastCrc;
            lastReset = req.requestResetPosAndImu;
            lastRecal = req.requestRecalibrateImu;
            lastWrite = req.requestWriteSettings;
            lastReadback = req.requestReadback;
            lastCrc = req.requestCrc;
            if (reset || recal) {
                if (reset) {
                    resets++;
                    pendingPositionReset = true;
                } else {
                    recalibrations++;
                }
                odo.resetCount++;
                calibrating = calibrateLoops;
                // the zero takes the turn rate of this moment as the gyro bias (AUTO-SPIN.md C1)
                pinpointBiasRadPerS = Double.isNaN(biasAfterZero) ? -turnRadPerS : biasAfterZero;
            }
            if (write) {
                settingsWrites++;
                deviceXOffsetMm = req.settingsXOffsetMm;
                deviceYOffsetMm = req.settingsYOffsetMm;
            }
            if (readback) {
                readbacks++;
                odo.readbackValid = false;
                readbackIn = 1;
            } else if (readbackIn > 0) {
                readbackIn--;
            } else if (readbackIn == 0 && !readbackSilent) {
                readbackIn = -1;
                if (badReadbacks > 0) {
                    badReadbacks--;
                    odo.readbackXOffsetMm = 0.0;
                    odo.readbackYOffsetMm = 0.0;
                } else {
                    odo.readbackXOffsetMm = deviceXOffsetMm;
                    odo.readbackYOffsetMm = deviceYOffsetMm;
                }
                odo.readbackValid = true;
            }
            if (crc && odo.deviceVersion >= 3) {
                crcRequests++;
                odo.crcOn = true;
            }
        }

        private void landZero() {
            if (pendingPositionReset) {
                pendingPositionReset = false;
                // resetPosAndIMU: the device pose reads (0, 0, 0) here from now on
                originXM = xM;
                originYM = yM;
                originHeadingRad = headingRad;
                pinpointErrRad = 0.0;
            }
        }
    }
}
