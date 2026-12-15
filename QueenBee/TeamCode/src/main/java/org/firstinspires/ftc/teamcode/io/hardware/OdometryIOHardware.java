package org.firstinspires.ftc.teamcode.io.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The goBILDA Pinpoint (CH I2C 3; LOCALIZATION.md 5, 6.1, 6.6; AUTO-SPIN.md 6.1 and 8; M1-PLAN.md section 4 and G8):
 * <ul>
 *   <li><b>One read per loop</b>: {@code update()} (status, pose, velocity, pod ticks in one bulk window), timed into
 *       {@code readNs} (a logged input, G13). A thrown read sets {@code connected} false and the status NOT_READY, counts
 *       the fault, and keeps the last values; it never throws.</li>
 *   <li>{@code getDeviceVersion()} until it answers: a throw <b>or a 0</b> is no answer (a failed REV I2C read returns
 *       zeros and does not throw, AUTO-SPIN.md 8.1; a Pinpoint still booting in INIT reads 0), retried once every
 *       {@link #VERSION_RETRY_LOOPS} loops, at most {@link #MAX_VERSION_TRIES} times, so CRC is not locked out by an
 *       early read. The version is a logged input ({@code deviceVersion}).</li>
 *   <li><b>Requests only</b> (rising edge of each {@link OdometryOutputs} flag), each through the
 *       {@link SlowWriteQueue}, one write per loop: the settings (offsets, resolution, directions, yaw scalar: four
 *       loops, one setting each), the read-back of the two offsets (reported as read; {@code PinpointSetup}, M3, owns the
 *       compare and the retry), CRC (only at firmware {@link #CRC_MIN_FIRMWARE} or newer: the driver throws on 1 and 2),
 *       {@code resetPosAndIMU}, and {@code recalibrateIMU}. Each reset or recalibrate call that returns without a throw
 *       counts in the logged {@code resetCount} (M3 G4), reported from the next {@code updateInputs}.</li>
 *   <li><b>No position write exists</b> ("reset once, never write", LOCALIZATION.md 6.1): the adapter has no setter for
 *       the pose, and {@code resetPosAndIMU} and {@code recalibrateIMU} are called only here, only as request handlers
 *       ({@code NoStrayGyroZeroTest}, {@code OdometryWrittenOnceTest}). Pedro's {@code PinpointLocalizer} is never built
 *       (its INIT zero and 500 ms sleep, AUTO-SPIN.md C1).</li>
 * </ul>
 */
public final class OdometryIOHardware implements OdometryIO, SlowTarget {
    /** {@code getDeviceVersion()} tries before giving up (each a throw or a 0) [TUNE]. */
    static final int MAX_VERSION_TRIES = 10;
    /** Loops between two {@code getDeviceVersion()} tries (about 0.5 s at 50 Hz) [TUNE]. */
    static final int VERSION_RETRY_LOOPS = 25;
    /** The oldest firmware that supports the CRC check (GoBildaPinpointDriver.java:617-619). */
    static final int CRC_MIN_FIRMWARE = 3;
    /** Settings steps: offsets, resolution, directions, yaw scalar. */
    static final int SETTINGS_STEPS = 4;

    private final Dev.Pinpoint dev;
    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final SlowWriteQueue slow;
    private final int id;

    private int versionTries;
    private long lastVersionTryLoop = Long.MIN_VALUE / 2;
    private int deviceVersion;
    private boolean crcOn;
    private boolean readbackValid;
    private double readbackX;
    private double readbackY;

    private double setXOffsetMm;
    private double setYOffsetMm;
    private double setTicksPerMm;
    private boolean setXReversed;
    private boolean setYReversed;
    private double setYawScalar = 1.0;

    private boolean lastWrite;
    private boolean lastReadback;
    private boolean lastCrc;
    private boolean lastReset;
    private boolean lastRecalibrate;

    private int resets;
    private int recalibrations;
    /** Reset and recalibrate writes that returned without a throw (the logged {@code OdometryInputs.resetCount}). */
    private int resetCount;

    OdometryIOHardware(Dev.Pinpoint dev, HardwareLoop loop, TxCounter tx, Faults faults, SlowWriteQueue slow) {
        this.dev = dev;
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.slow = slow;
        this.id = faults.register("Pinpoint");
        if (dev == null) {
            faults.setConnected(id, false);
        }
    }

    /** The device id (slow writes and the transaction list). */
    int id() {
        return id;
    }

    @Override
    public void updateInputs(OdometryInputs in) {
        in.deviceVersion = deviceVersion;
        in.crcOn = crcOn;
        in.readbackValid = readbackValid;
        in.readbackXOffsetMm = readbackX;
        in.readbackYOffsetMm = readbackY;
        in.resetCount = resetCount;
        if (dev == null) {
            in.connected = false;
            in.status = OdometryInputs.Status.NOT_READY;
            in.readNs = 0L;
            in.sampleNs = loop.nowNs();
            return;
        }
        if (deviceVersion <= 0 && versionTries < MAX_VERSION_TRIES
                && loop.loopIndex - lastVersionTryLoop >= VERSION_RETRY_LOOPS) {
            versionTries++;
            lastVersionTryLoop = loop.loopIndex;
            tx.add(TxKind.I2C_READ, id);
            try {
                int v = dev.deviceVersion();
                deviceVersion = v > 0 ? v : 0; // 0 is no answer (a failed read returns zeros): try again later
                in.deviceVersion = deviceVersion;
            } catch (Throwable t) {
                faults.fault(id);
            }
        }
        long t0 = loop.nowNs();
        tx.add(TxKind.I2C_READ, id);
        try {
            dev.update();
            in.status = dev.status();
            in.deviceHz = dev.frequencyHz();
            in.xMm = dev.xMm();
            in.yMm = dev.yMm();
            in.headingRad = dev.headingRad();
            in.vxMmPerS = dev.vxMmPerS();
            in.vyMmPerS = dev.vyMmPerS();
            in.omegaRadPerS = dev.omegaRadPerS();
            in.xPodTicks = dev.encoderX();
            in.yPodTicks = dev.encoderY();
            in.connected = true;
            faults.setConnected(id, true);
        } catch (Throwable t) {
            in.connected = false;
            in.status = OdometryInputs.Status.NOT_READY;
            faults.fault(id);
        }
        long t1 = loop.nowNs();
        in.readNs = t1 - t0;
        in.sampleNs = t1;
    }

    @Override
    public void applyOutputs(OdometryOutputs out) {
        if (dev != null) {
            if (out.requestWriteSettings && !lastWrite) {
                setXOffsetMm = out.settingsXOffsetMm;
                setYOffsetMm = out.settingsYOffsetMm;
                setTicksPerMm = out.settingsTicksPerMm;
                setXReversed = out.settingsXReversed;
                setYReversed = out.settingsYReversed;
                setYawScalar = out.settingsYawScalar;
                readbackValid = false;
                slow.offer(SlowWriteQueue.Kind.PINPOINT_SETTINGS, id, 0, 0.0);
            }
            if (out.requestReadback && !lastReadback) {
                readbackValid = false;
                slow.offer(SlowWriteQueue.Kind.PINPOINT_READBACK, id, 0, 0.0);
            }
            if (out.requestCrc && !lastCrc && !crcOn && deviceVersion >= CRC_MIN_FIRMWARE) {
                slow.offer(SlowWriteQueue.Kind.PINPOINT_CRC, id, 0, 0.0);
            }
            if (out.requestResetPosAndImu && !lastReset) {
                slow.offer(SlowWriteQueue.Kind.PINPOINT_RESET_POS_AND_IMU, id, 0, 0.0);
            }
            if (out.requestRecalibrateImu && !lastRecalibrate) {
                slow.offer(SlowWriteQueue.Kind.PINPOINT_RECALIBRATE_IMU, id, 0, 0.0);
            }
        }
        lastWrite = out.requestWriteSettings;
        lastReadback = out.requestReadback;
        lastCrc = out.requestCrc;
        lastReset = out.requestResetPosAndImu;
        lastRecalibrate = out.requestRecalibrateImu;
    }

    /** The request handlers, run by the slow-write queue one per loop. Never throws. */
    @Override
    public void slowWrite(SlowWriteQueue.Kind kind, int arg, double value) {
        if (dev == null) {
            return;
        }
        try {
            switch (kind) {
                case PINPOINT_SETTINGS:
                    writeSetting(arg);
                    if (arg + 1 < SETTINGS_STEPS) {
                        slow.offer(SlowWriteQueue.Kind.PINPOINT_SETTINGS, id, arg + 1, 0.0);
                    }
                    break;
                case PINPOINT_READBACK:
                    readbackX = dev.readXOffsetMm();
                    readbackY = dev.readYOffsetMm();
                    readbackValid = true;
                    break;
                case PINPOINT_CRC:
                    if (deviceVersion >= CRC_MIN_FIRMWARE) {
                        dev.enableCrc();
                        crcOn = true;
                    }
                    break;
                case PINPOINT_RESET_POS_AND_IMU:
                    resets++;
                    dev.resetPosAndImu();
                    resetCount++; // landed: the call returned without a throw
                    break;
                case PINPOINT_RECALIBRATE_IMU:
                    recalibrations++;
                    dev.recalibrateImu();
                    resetCount++;
                    break;
                default:
                    break;
            }
        } catch (Throwable t) {
            faults.fault(id);
        }
    }

    private void writeSetting(int step) {
        switch (step) {
            case 0:
                dev.setOffsetsMm(setXOffsetMm, setYOffsetMm);
                break;
            case 1:
                if (setTicksPerMm > 0.0) {
                    dev.setTicksPerMm(setTicksPerMm);
                } else {
                    dev.setFourBarPods();
                }
                break;
            case 2:
                dev.setEncoderDirections(setXReversed, setYReversed);
                break;
            default:
                dev.setYawScalar(setYawScalar);
                break;
        }
    }

    /** {@code resetPosAndIMU} calls sent (the one position write; tests). */
    int resets() {
        return resets;
    }

    /** {@code recalibrateIMU} calls sent (tests). */
    int recalibrations() {
        return recalibrations;
    }

    /** The live adapter for the Pinpoint named {@code name}, or null when the configuration has none. Never throws. */
    static Dev.Pinpoint sdk(HardwareMap map, String name) {
        try {
            GoBildaPinpointDriver p = map.tryGet(GoBildaPinpointDriver.class, name);
            return p == null ? null : new SdkPinpoint(p);
        } catch (Throwable t) {
            return null;
        }
    }

    /** The driver's status as the logged enum. */
    static OdometryInputs.Status status(GoBildaPinpointDriver.DeviceStatus s) {
        if (s == null) {
            return OdometryInputs.Status.NOT_READY;
        }
        switch (s) {
            case READY:
                return OdometryInputs.Status.READY;
            case CALIBRATING:
                return OdometryInputs.Status.CALIBRATING;
            case FAULT_X_POD_NOT_DETECTED:
                return OdometryInputs.Status.FAULT_X_POD_NOT_DETECTED;
            case FAULT_Y_POD_NOT_DETECTED:
                return OdometryInputs.Status.FAULT_Y_POD_NOT_DETECTED;
            case FAULT_NO_PODS_DETECTED:
                return OdometryInputs.Status.FAULT_NO_PODS_DETECTED;
            case FAULT_IMU_RUNAWAY:
                return OdometryInputs.Status.FAULT_IMU_RUNAWAY;
            case FAULT_BAD_READ:
                return OdometryInputs.Status.FAULT_BAD_READ;
            default:
                return OdometryInputs.Status.NOT_READY;
        }
    }

    /** The live Pinpoint adapter (lives here so the gyro-zero calls exist in one file only, LOCALIZATION.md 6.6.1). */
    private static final class SdkPinpoint implements Dev.Pinpoint {
        private final GoBildaPinpointDriver p;

        SdkPinpoint(GoBildaPinpointDriver p) {
            this.p = p;
        }

        @Override
        public void update() {
            p.update();
        }

        @Override
        public OdometryInputs.Status status() {
            return OdometryIOHardware.status(p.getDeviceStatus());
        }

        @Override
        public double frequencyHz() {
            return p.getFrequency();
        }

        @Override
        public int encoderX() {
            return p.getEncoderX();
        }

        @Override
        public int encoderY() {
            return p.getEncoderY();
        }

        @Override
        public double xMm() {
            return p.getPosX(DistanceUnit.MM);
        }

        @Override
        public double yMm() {
            return p.getPosY(DistanceUnit.MM);
        }

        @Override
        public double headingRad() {
            return p.getHeading(UnnormalizedAngleUnit.RADIANS);
        }

        @Override
        public double vxMmPerS() {
            return p.getVelX(DistanceUnit.MM);
        }

        @Override
        public double vyMmPerS() {
            return p.getVelY(DistanceUnit.MM);
        }

        @Override
        public double omegaRadPerS() {
            return p.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        }

        @Override
        public int deviceVersion() {
            return p.getDeviceVersion();
        }

        @Override
        public void enableCrc() {
            p.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
        }

        @Override
        public void setOffsetsMm(double xOffsetMm, double yOffsetMm) {
            p.setOffsets(xOffsetMm, yOffsetMm, DistanceUnit.MM);
        }

        @Override
        public void setFourBarPods() {
            p.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        }

        @Override
        public void setTicksPerMm(double ticksPerMm) {
            p.setEncoderResolution(ticksPerMm, DistanceUnit.MM);
        }

        @Override
        public void setEncoderDirections(boolean xReversed, boolean yReversed) {
            p.setEncoderDirections(
                    xReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    yReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        }

        @Override
        public void setYawScalar(double scalar) {
            p.setYawScalar(scalar);
        }

        @Override
        public double readXOffsetMm() {
            return p.getXOffset(DistanceUnit.MM);
        }

        @Override
        public double readYOffsetMm() {
            return p.getYOffset(DistanceUnit.MM);
        }

        @Override
        public void resetPosAndImu() {
            p.resetPosAndIMU();
        }

        @Override
        public void recalibrateImu() {
            p.recalibrateIMU();
        }
    }
}
