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

    /** The tunables root ({@code TuningShadow} names its fields "Loc.NAME", as in {@code QbTuning}). */
    public static final class Tunables {
        private Tunables() {
        }

        /** The {@code QbTuning.Loc} names the SPIN guards read, with the same defaults. */
        public static final class Loc {
            private Loc() {
            }

            public static boolean DISABLE_GYRO_GUARD;
            public static double BUMP_ACCEL_MPS2;
            public static double BUMP_ALPHA_RADPS2;
            public static double IMU_BURST_S;
            public static double TILT_ON_DEG;
            public static double TILT_OFF_DEG;
            public static double TILT_OFF_HOLD_S;
            public static double TILT_FULL_DEG;
            public static int PINPOINT_CONFIG_TRIES;
            public static double ODOM_JUMP_SPEED_K;
            public static double ODOM_JUMP_MARGIN_M;
            public static double ODOM_MAX_TURN_DPS;
            public static int ODOM_FAULT_WINDOW;
            public static int ODOM_FAULT_WINDOW_LOOPS;
            public static int ODOM_FAULT_RUN;
            public static int ODOM_RESET_CONFIRM;
            public static double HEADING_SWITCH_DEG;
            public static double HEADING_SWITCH_FRAC;
            public static double HEADING_WINDOW_S;
            public static double HEADING_SEED_TRIP_DEG;
            public static int HEADING_SEED_CHECKS;
            public static int IMU_FROZEN_SAMPLES;
            public static double IMU_FROZEN_TURN_DEG;
            public static int IMU_HEALTHY_SAMPLES;
            public static double IMU_REINIT_PERIOD_S;
            public static int AUTO_HEADING_DISAGREE_ACTION;
            public static int GYRO_STILL_TICKS;
            public static double GYRO_STILL_IMU_DPS;
            public static double GYRO_STILL_S;
            public static double GYRO_DRIFT_MAX_DPS;
            public static int GYRO_MAX_ZEROS;
            public static double SEED_MOVED_M;
            public static double SEED_MOVED_DEG;
            public static double GYRO_RECOVERY_STILL_S;
            public static double START_ASSERT_MAX_S;
            public static double START_POSE_TOL_IN;
            public static double START_POSE_TOL_DEG;
            public static int GATE_ODOM_LOOPS;
            public static double GATE_TURN_AT_REST_DPS;
            public static double GATE_HEADING_DEG;
            public static double GATE_IMU_DEG;
            public static double GATE_TAG_DEG;
            public static double GATE_RETRY_S;
            public static double GATE_EARLY_S;
            public static double SPIN_TURN_CMD;
            public static double SPIN_NO_PROGRESS_S;
            public static double SPIN_IMU_DPS;
            public static double SPIN_IMU_S;
            public static double SPIN_PATH_TURN_DPS;
            public static double SPIN_TRANSLATE_MPS;
            public static double STILL_TURN_DEG;
        }
    }

    /** Every tunable back to its {@code QbTuning.Loc} default (call in {@code @Before}). */
    public static void defaults() {
        Tunables.Loc.DISABLE_GYRO_GUARD = false;
        Tunables.Loc.BUMP_ACCEL_MPS2 = 8.0;
        Tunables.Loc.BUMP_ALPHA_RADPS2 = 30.0;
        Tunables.Loc.IMU_BURST_S = 0.5;
        Tunables.Loc.TILT_ON_DEG = 2.0;
        Tunables.Loc.TILT_OFF_DEG = 1.2;
        Tunables.Loc.TILT_OFF_HOLD_S = 0.2;
        Tunables.Loc.TILT_FULL_DEG = 4.0;
        Tunables.Loc.PINPOINT_CONFIG_TRIES = 3;
        Tunables.Loc.ODOM_JUMP_SPEED_K = 1.5;
        Tunables.Loc.ODOM_JUMP_MARGIN_M = 0.05;
        Tunables.Loc.ODOM_MAX_TURN_DPS = 540.0;
        Tunables.Loc.ODOM_FAULT_WINDOW = 6;
        Tunables.Loc.ODOM_FAULT_WINDOW_LOOPS = 20;
        Tunables.Loc.ODOM_FAULT_RUN = 5;
        Tunables.Loc.ODOM_RESET_CONFIRM = 3;
        Tunables.Loc.HEADING_SWITCH_DEG = 5.0;
        Tunables.Loc.HEADING_SWITCH_FRAC = 0.03;
        Tunables.Loc.HEADING_WINDOW_S = 2.0;
        Tunables.Loc.HEADING_SEED_TRIP_DEG = 10.0;
        Tunables.Loc.HEADING_SEED_CHECKS = 3;
        Tunables.Loc.IMU_FROZEN_SAMPLES = 10;
        Tunables.Loc.IMU_FROZEN_TURN_DEG = 5.0;
        Tunables.Loc.IMU_HEALTHY_SAMPLES = 10;
        Tunables.Loc.IMU_REINIT_PERIOD_S = 2.0;
        Tunables.Loc.AUTO_HEADING_DISAGREE_ACTION = 0;
        Tunables.Loc.GYRO_STILL_TICKS = 8;
        Tunables.Loc.GYRO_STILL_IMU_DPS = 0.5;
        Tunables.Loc.GYRO_STILL_S = 1.0;
        Tunables.Loc.GYRO_DRIFT_MAX_DPS = 0.3;
        Tunables.Loc.GYRO_MAX_ZEROS = 3;
        Tunables.Loc.SEED_MOVED_M = 0.0762;
        Tunables.Loc.SEED_MOVED_DEG = 5.0;
        Tunables.Loc.GYRO_RECOVERY_STILL_S = 1.5;
        Tunables.Loc.START_ASSERT_MAX_S = 0.5;
        Tunables.Loc.START_POSE_TOL_IN = 3.0;
        Tunables.Loc.START_POSE_TOL_DEG = 5.0;
        Tunables.Loc.GATE_ODOM_LOOPS = 10;
        Tunables.Loc.GATE_TURN_AT_REST_DPS = 2.0;
        Tunables.Loc.GATE_HEADING_DEG = 5.0;
        Tunables.Loc.GATE_IMU_DEG = 3.0;
        Tunables.Loc.GATE_TAG_DEG = 4.0;
        Tunables.Loc.GATE_RETRY_S = 2.0;
        Tunables.Loc.GATE_EARLY_S = 3.0;
        Tunables.Loc.SPIN_TURN_CMD = 0.8;
        Tunables.Loc.SPIN_NO_PROGRESS_S = 1.5;
        Tunables.Loc.SPIN_IMU_DPS = 90.0;
        Tunables.Loc.SPIN_IMU_S = 1.0;
        Tunables.Loc.SPIN_PATH_TURN_DPS = 15.0;
        Tunables.Loc.SPIN_TRANSLATE_MPS = 0.1;
        Tunables.Loc.STILL_TURN_DEG = 2.0;
    }

    /** A tuning view over {@link Tunables} as they are now (set the statics first). */
    public static TuningShadow view() {
        return new TuningShadow(Tunables.class);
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
